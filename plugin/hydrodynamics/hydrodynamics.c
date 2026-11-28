// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Hydrodynamics: a passive-force plugin for bodies that move in water.
//
// The plugin "robosim.hydrodynamics" adds forces to qfrc_passive for every body that references one of
// its instances (a body-level <plugin instance="..."/> in MJCF). It replaces MuJoCo's own fluid model
// (opt.density and opt.viscosity stay 0) with the standard marine-vehicle model of Fossen,
// "Handbook of Marine Craft Hydrodynamics and Motion Control", for a flat water surface and a
// constant current.
//
// Frames and notation
//   World frame: +Z is up. The water surface is the plane z = surface.
//   Body frame:  the frame of the body that carries the plugin, rotation R = xmat (body to world),
//                origin x = xpos. All forces are applied at x, so x is the reference point of the
//                velocities below and the origin of the offsets in the config.
//   nu = [v; w]: the velocity of the body frame origin (v) and the angular velocity (w), in the body
//                frame. The six components are surge, sway, heave, roll, pitch, yaw. Six-number
//                config values follow this order.
//   nu_r:        velocity relative to the water: v_r = v - R^T v_c (v_c: current in the world frame),
//                w_r = w. The current is uniform, so it has no angular part.
//
// The three effects (each acts on every body; see the config attributes below)
//
//   1. Buoyancy.   F_b = -rho * V * s * g          (g = opt.gravity, so F_b points against gravity)
//      at the centre of buoyancy p = x + R c, which adds the torque (R c) x F_b about x.
//      V is the displaced volume of the fully submerged body, c the offset of its centre of buoyancy
//      in the body frame, and s in [0, 1] the submerged fraction.
//
//      Submerged fraction. The displaced volume is assumed to be spread evenly over a vertical extent
//      H centred on the centre of buoyancy, like a body with vertical walls. Then the part under the
//      surface is proportional to how much of that extent is under the surface:
//          s = clamp(0.5 + (surface - z_p) / H, 0, 1)        (z_p: world height of p)
//      This is a model, not a mesh intersection: the extent does not change with the body's attitude.
//      The buoyancy changes linearly with depth over the range of H, with the stiffness
//      rho * g * V / H (force per metre of heave) as for a floating prism.
//
//   2. Damping.    tau_k = -(D_l[k] + D_q[k] * |nu_r[k]|) * nu_r[k]         for k = 0..5
//      Linear plus quadratic drag in each of the six degrees of freedom, on the velocity relative to
//      the water (Fossen's -(D_l + D_q(|nu_r|)) nu_r with diagonal matrices). Entries 0..2 are forces,
//      entries 3..5 torques, both in the body frame. D_l and D_q are positive.
//
//   3. Added-mass Coriolis and centripetal terms (Fossen's -C_A(nu_r) nu_r). With the diagonal added
//      mass matrix A = diag(A_v, A_w) (A_v = [A_0, A_1, A_2], A_w = [A_3, A_4, A_5]), a1 = A_v v_r
//      and a2 = A_w w_r (the momentum the body drags along), the force and torque are
//          F   = a1 x w_r
//          tau = a1 x v_r + a2 x w_r
//      The added-mass inertia itself (-A d(nu_r)/dt) is not applied. A model adds it to the body's
//      inertia, for example as joint armature.
//
// All forces are computed from the velocity and pose of the current step and written into
// qfrc_passive through mj_applyFT, so they act like MuJoCo's own passive forces: explicitly, with the
// integrator's step. A stiff damping on a light body needs a time step below mass / (D_l + 2 * D_q * |nu|).
//
// World mode. An instance that no body names and that sets only the water attributes (and `density`
// explicitly) is a world instance: it acts on every moving body of the model and computes each body's
// buoyancy and drag from the body's own colliding geoms, with MuJoCo's ellipsoid fluid model and the
// exact volume of each geom under the surface (hydro_world.c). A body that carries an instance of its
// own is skipped by the world instance and keeps the per-body model above exactly.
//
// Memory and threads. An instance's parsed config lives in one block that init allocates and destroy
// frees (a world instance's geometry cache is a second block, owned by the first). compute only reads
// those blocks and the model, and writes only to the mjData it is given, so different mjData of one
// model can be stepped from different threads. compute never allocates (mj_applyFT uses the mjData
// stack).

#include <stddef.h>
#include <stdint.h>

#include <mujoco/mujoco.h>
#include "hydrodynamics.h"
#include "hydro_world.h"

#define HYDRO_PLUGIN_NAME "robosim.hydrodynamics"

// Config attributes. Each is a plain MJCF config value of the plugin instance:
//   <config key="density" value="1025"/>
// Numbers are written separated by spaces. A missing or empty attribute keeps its default.
//
//   water (the same value on every instance that should see the same water; a world instance has only
//   these, and must set density):
//     density          kg/m^3  (one number, > 0, default 1000)
//     surface          m       world height of the flat water surface (default 0)
//     current          m/s     world-frame water velocity, 3 numbers (default 0 0 0)
//   body:
//     volume           m^3     displaced volume of the fully submerged body (>= 0, default 0: no buoyancy)
//     buoyancy_center  m       centre of buoyancy in the body frame, 3 numbers (default 0 0 0)
//     height           m       vertical extent of the body (> 0, required when volume > 0)
//     linear_damping   6 numbers >= 0: surge sway heave [N s/m], roll pitch yaw [N m s/rad]
//     quadratic_damping 6 numbers >= 0: surge sway heave [N s^2/m^2], roll pitch yaw [N m s^2/rad^2]
//     added_mass       6 numbers >= 0: surge sway heave [kg], roll pitch yaw [kg m^2]
static const char* const kAttributes[] = {
  "density", "surface", "current",
  "volume", "buoyancy_center", "height",
  "linear_damping", "quadratic_damping", "added_mass",
};
enum {
  kNumAttributes = sizeof(kAttributes) / sizeof(kAttributes[0]),
  kNumWaterAttributes = 3,  // the first entries of kAttributes: density, surface, current
};

// The parsed config of one plugin instance, and the bodies that use it. Allocated by init, stored in
// mjData::plugin_data, and never modified afterwards.
typedef struct {
  mjtNum density;
  mjtNum surface;
  mjtNum current[3];
  mjtNum volume;
  mjtNum center[3];
  mjtNum height;
  mjtNum linear[6];
  mjtNum quadratic[6];
  mjtNum added_mass[6];
  HydroWorld* world;  // the geometry cache of a world instance, NULL for a per-body instance
  int nbody;
  int body[];  // ids of the bodies with m->body_plugin == instance (C99 flexible array member)
} HydroInstance;


//---------------------------------- config parsing -------------------------------------------------

// The text is parsed here instead of with strtod: strtod depends on the C locale (a decimal comma
// would read "0.5" as 0), and the library is also built without the C runtime.

static int hydroIsSpace(char c) {
  return c == ' ' || c == '\t' || c == '\n' || c == '\r';
}

static int hydroIsFinite(mjtNum x) {
  return x - x == 0;  // false for NaN and for +-infinity
}

// Parses one decimal number (optional sign, digits with an optional point, optional exponent: "-1.5",
// ".25", "2e-3") at *cursor and moves *cursor behind it. Returns 1 on success and 0 when the text at
// the cursor is not a finite number that ends at a blank or at the end of the string.
//
// The digits are accumulated into an integer-valued double and then scaled by one power of ten. For
// up to 15 significant digits and an exponent within +-22 that is a single correctly rounded step; for
// more digits or a larger exponent the result can be off by a few units in the last place, which is
// far below what physical parameters mean.
static int hydroParseNumber(const char** cursor, mjtNum* value) {
  const char* p = *cursor;
  int negative = 0;
  if (*p == '+' || *p == '-') {
    negative = (*p == '-');
    p++;
  }

  double mantissa = 0;
  int digits = 0;     // number of digits read, leading zeros included
  int exponent = 0;   // power of ten the mantissa still has to be multiplied with
  int after_point = 0;
  for (;; p++) {
    if (*p >= '0' && *p <= '9') {
      digits++;
      if (mantissa < 1e17) {
        mantissa = mantissa * 10 + (*p - '0');
        if (after_point) exponent--;
      } else if (!after_point) {
        exponent++;  // a digit beyond the precision of a double: dropped, but it still counts as a place
      }
    } else if (*p == '.' && !after_point) {
      after_point = 1;
    } else {
      break;
    }
  }
  if (digits == 0) return 0;

  if (*p == 'e' || *p == 'E') {
    p++;
    int exp_negative = 0;
    if (*p == '+' || *p == '-') {
      exp_negative = (*p == '-');
      p++;
    }
    if (*p < '0' || *p > '9') return 0;
    int written = 0;
    while (*p >= '0' && *p <= '9') {
      if (written < 10000) written = written * 10 + (*p - '0');  // saturates; the result is infinite anyway
      p++;
    }
    exponent += exp_negative ? -written : written;
  }

  // the number must end at a blank or at the end of the text
  if (*p != '\0' && !hydroIsSpace(*p)) return 0;

  double scale = 1;
  for (int i = 0; i < (exponent < 0 ? -exponent : exponent); i++) scale *= 10;
  double result = exponent < 0 ? mantissa / scale : mantissa * scale;
  if (mantissa == 0) result = 0;  // 0 * infinity would be NaN
  if (!hydroIsFinite((mjtNum)result)) return 0;

  *value = (mjtNum)(negative ? -result : result);
  *cursor = p;
  return 1;
}

// Parses exactly n numbers separated by blanks. Returns 1 on success.
static int hydroParseNumbers(const char* text, int n, mjtNum* out) {
  const char* p = text;
  for (int i = 0; i < n; i++) {
    while (hydroIsSpace(*p)) p++;
    if (!hydroParseNumber(&p, out + i)) return 0;
  }
  while (hydroIsSpace(*p)) p++;
  return *p == '\0';
}

// Name of an instance for messages.
static const char* hydroInstanceName(const mjModel* m, int instance) {
  const char* name = mj_id2name(m, mjOBJ_PLUGIN, instance);
  return (name && name[0]) ? name : "(unnamed)";
}

// Reads the attribute `key` as n numbers into out. A missing or empty attribute leaves out unchanged
// (the caller has stored the default there). Returns 0 on success and -1 on malformed text.
static int hydroReadNumbers(const mjModel* m, int instance, const char* key, int n, mjtNum* out) {
  const char* text = mj_getPluginConfig(m, instance, key);
  if (!text) return 0;
  const char* p = text;
  while (hydroIsSpace(*p)) p++;
  if (*p == '\0') return 0;

  if (!hydroParseNumbers(text, n, out)) {
    mju_warning(HYDRO_PLUGIN_NAME " instance '%s': attribute '%s' must hold %d finite number(s), got '%s'",
                hydroInstanceName(m, instance), key, n, text);
    return -1;
  }
  return 0;
}

static int hydroAllAtLeast(const mjtNum* values, int n, mjtNum minimum) {
  for (int i = 0; i < n; i++) {
    if (values[i] < minimum) return 0;
  }
  return 1;
}

// 1 when the attribute is set to something other than blanks.
static int hydroAttributeSet(const mjModel* m, int instance, const char* key) {
  const char* text = mj_getPluginConfig(m, instance, key);
  if (!text) return 0;
  while (hydroIsSpace(*text)) text++;
  return *text != '\0';
}

static int hydroBodyCount(const mjModel* m, int instance) {
  int count = 0;
  for (int b = 0; b < m->nbody; b++) {
    if (m->body_plugin[b] == instance) count++;
  }
  return count;
}

// A world instance is one that no body names, that sets `density`, and that sets no body attribute
// (volume, buoyancy_center, height, the damping and the added mass): it only describes the water.
static int hydroIsWorldInstance(const mjModel* m, int instance) {
  if (hydroBodyCount(m, instance) != 0 || hydroAttributeSet(m, instance, "density") == 0) return 0;
  for (int i = kNumWaterAttributes; i < kNumAttributes; i++) {
    if (hydroAttributeSet(m, instance, kAttributes[i])) return 0;
  }
  return 1;
}

// Fills the instance from the config of the plugin instance and checks the values. Returns 0 on
// success; on failure it has written a warning that names the attribute and returns -1.
static int hydroReadConfig(const mjModel* m, int instance, HydroInstance* h) {
  h->density = 1000;
  h->surface = 0;
  mju_zero(h->current, 3);
  h->volume = 0;
  mju_zero(h->center, 3);
  h->height = 0;
  mju_zero(h->linear, 6);
  mju_zero(h->quadratic, 6);
  mju_zero(h->added_mass, 6);

  if (hydroReadNumbers(m, instance, "density", 1, &h->density) ||
      hydroReadNumbers(m, instance, "surface", 1, &h->surface) ||
      hydroReadNumbers(m, instance, "current", 3, h->current) ||
      hydroReadNumbers(m, instance, "volume", 1, &h->volume) ||
      hydroReadNumbers(m, instance, "buoyancy_center", 3, h->center) ||
      hydroReadNumbers(m, instance, "height", 1, &h->height) ||
      hydroReadNumbers(m, instance, "linear_damping", 6, h->linear) ||
      hydroReadNumbers(m, instance, "quadratic_damping", 6, h->quadratic) ||
      hydroReadNumbers(m, instance, "added_mass", 6, h->added_mass)) {
    return -1;
  }

  const char* range_error = NULL;
  const char* attribute = NULL;
  if (!(h->density > 0)) {
    attribute = "density";
    range_error = "must be greater than 0";
  } else if (h->volume < 0) {
    attribute = "volume";
    range_error = "must not be negative";
  } else if (h->volume > 0 && !(h->height > 0)) {
    attribute = "height";
    range_error = "must be greater than 0 when volume is set";
  } else if (!hydroAllAtLeast(h->linear, 6, 0)) {
    attribute = "linear_damping";
    range_error = "must not hold negative numbers";
  } else if (!hydroAllAtLeast(h->quadratic, 6, 0)) {
    attribute = "quadratic_damping";
    range_error = "must not hold negative numbers";
  } else if (!hydroAllAtLeast(h->added_mass, 6, 0)) {
    attribute = "added_mass";
    range_error = "must not hold negative numbers";
  }
  if (range_error) {
    mju_warning(HYDRO_PLUGIN_NAME " instance '%s': attribute '%s' %s",
                hydroInstanceName(m, instance), attribute, range_error);
    return -1;
  }
  return 0;
}


//---------------------------------- the forces -----------------------------------------------------

// Submerged fraction s of the displaced volume, see the model at the top of this file.
static mjtNum hydroSubmergedFraction(mjtNum z, mjtNum surface, mjtNum height) {
  mjtNum s = 0.5 + (surface - z) / height;
  return s < 0 ? 0 : (s > 1 ? 1 : s);
}

static mjtNum hydroAbs(mjtNum x) {
  return x < 0 ? -x : x;
}

// Adds the force and torque on one body to qfrc_passive.
static void hydroApplyToBody(const mjModel* m, mjData* d, const HydroInstance* h, int body) {
  const mjtNum* pos = d->xpos + 3*body;
  const mjtNum* rot = d->xmat + 9*body;

  // velocity of the body frame origin in the body frame; mj_objectVelocity orders it [angular; linear]
  mjtNum velocity[6];
  mj_objectVelocity(m, d, mjOBJ_XBODY, body, velocity, /*flg_local=*/1);

  // nu_r: velocity relative to the water, ordered surge sway heave roll pitch yaw
  mjtNum current[3], nu[6];
  mju_mulMatTVec3(current, rot, h->current);
  for (int k = 0; k < 3; k++) {
    nu[k] = velocity[3 + k] - current[k];
    nu[3 + k] = velocity[k];
  }
  const mjtNum* v = nu;      // v_r
  const mjtNum* w = nu + 3;  // w_r

  // damping, in the body frame: first the forces, then the torques
  mjtNum force[3], torque[3];
  for (int k = 0; k < 3; k++) {
    force[k] = -(h->linear[k] + h->quadratic[k] * hydroAbs(v[k])) * v[k];
    torque[k] = -(h->linear[3 + k] + h->quadratic[3 + k] * hydroAbs(w[k])) * w[k];
  }

  // added-mass Coriolis and centripetal terms, in the body frame
  mjtNum a1[3] = {h->added_mass[0] * v[0], h->added_mass[1] * v[1], h->added_mass[2] * v[2]};
  mjtNum a2[3] = {h->added_mass[3] * w[0], h->added_mass[4] * w[1], h->added_mass[5] * w[2]};
  mjtNum cross[3];
  mju_cross(cross, a1, w);
  for (int k = 0; k < 3; k++) force[k] += cross[k];
  mju_cross(cross, a1, v);
  for (int k = 0; k < 3; k++) torque[k] += cross[k];
  mju_cross(cross, a2, w);
  for (int k = 0; k < 3; k++) torque[k] += cross[k];

  // to the world frame
  mjtNum world_force[3], world_torque[3];
  mju_mulMatVec3(world_force, rot, force);
  mju_mulMatVec3(world_torque, rot, torque);

  // buoyancy, in the world frame: the force at the centre of buoyancy, and its torque about the body
  // frame origin, where the other forces act
  if (h->volume > 0) {
    mjtNum lever[3];
    mju_mulMatVec3(lever, rot, h->center);
    mjtNum s = hydroSubmergedFraction(pos[2] + lever[2], h->surface, h->height);
    mjtNum magnitude = -h->density * h->volume * s;
    mjtNum buoyancy[3] = {
      magnitude * m->opt.gravity[0], magnitude * m->opt.gravity[1], magnitude * m->opt.gravity[2]
    };
    mju_cross(cross, lever, buoyancy);
    for (int k = 0; k < 3; k++) {
      world_force[k] += buoyancy[k];
      world_torque[k] += cross[k];
    }
  }

  mj_applyFT(m, d, world_force, world_torque, pos, body, d->qfrc_passive);
}


//---------------------------------- plugin callbacks -----------------------------------------------

// The plugin keeps no state that changes while stepping, so it has nothing to save or reset.
static int hydroNstate(const mjModel* m, int instance) {
  (void)m;
  (void)instance;
  return 0;
}

static void hydroReset(const mjModel* m, mjtNum* plugin_state, void* plugin_data, int instance) {
  (void)m;
  (void)plugin_state;
  (void)plugin_data;
  (void)instance;
}

// Called when an mjData is created. Returns 0 on success; -1 makes mj_makeData fail.
static int hydroInit(const mjModel* m, mjData* d, int instance) {
  const int nbody = hydroBodyCount(m, instance);
  const int world_mode = hydroIsWorldInstance(m, instance);
  if (nbody == 0 && world_mode == 0) {
    mju_warning(HYDRO_PLUGIN_NAME " instance '%s' is not used by any body", hydroInstanceName(m, instance));
  }

  // Every world instance acts on every moving body, so a second one would apply the water twice.
  if (world_mode) {
    for (int other = 0; other < instance; other++) {
      if (m->plugin[other] == m->plugin[instance] && hydroIsWorldInstance(m, other)) {
        mju_warning(HYDRO_PLUGIN_NAME " instance '%s': the model has a second world instance ('%s'); a world "
                    "instance acts on every moving body, so only one is allowed",
                    hydroInstanceName(m, instance), hydroInstanceName(m, other));
        return -1;
      }
    }
  }

  HydroInstance* h = (HydroInstance*)mju_malloc(sizeof(HydroInstance) + sizeof(int) * (size_t)nbody);
  if (!h) {
    mju_warning(HYDRO_PLUGIN_NAME " instance '%s': could not allocate memory", hydroInstanceName(m, instance));
    return -1;
  }
  h->world = NULL;
  if (hydroReadConfig(m, instance, h) != 0) {
    mju_free(h);
    return -1;
  }
  if (world_mode) {
    h->world = hydroWorldCreate(m, instance, hydroInstanceName(m, instance), h->density, h->surface, h->current);
    if (!h->world) {  // hydroWorldCreate has written the warning
      mju_free(h);
      return -1;
    }
  }

  h->nbody = 0;
  for (int b = 0; b < m->nbody; b++) {
    if (m->body_plugin[b] == instance) h->body[h->nbody++] = b;
  }
  d->plugin_data[instance] = (uintptr_t)h;
  return 0;
}

// Called when an mjData is deleted. mj_copyData needs no callback: the copy has made its own block in
// init, from the same model.
static void hydroDestroy(mjData* d, int instance) {
  HydroInstance* h = (HydroInstance*)d->plugin_data[instance];
  hydroWorldDestroy(h->world);
  mju_free(h);
  d->plugin_data[instance] = 0;
}

// Called in every mj_passive, after the velocities (mj_comVel) are up to date.
static void hydroCompute(const mjModel* m, mjData* d, int instance, int capability_bit) {
  (void)capability_bit;  // always mjPLUGIN_PASSIVE: the plugin has no other capability
  const HydroInstance* h = (const HydroInstance*)d->plugin_data[instance];
  if (h->world) hydroWorldCompute(m, d, h->world);
  for (int i = 0; i < h->nbody; i++) {  // none for a world instance
    hydroApplyToBody(m, d, h, h->body[i]);
  }
}

void hydroRegisterPlugin(void) {
  mjpPlugin plugin;
  mjp_defaultPlugin(&plugin);

  plugin.name = HYDRO_PLUGIN_NAME;
  plugin.capabilityflags |= mjPLUGIN_PASSIVE;
  plugin.nattribute = kNumAttributes;
  plugin.attributes = kAttributes;
  plugin.nstate = hydroNstate;
  plugin.init = hydroInit;
  plugin.destroy = hydroDestroy;
  plugin.reset = hydroReset;
  plugin.compute = hydroCompute;

  mjp_registerPlugin(&plugin);
}
