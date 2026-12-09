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
// constant current, and with linear waves inside wave zones (see "Waves" below).
//
// Frames and notation
//   World frame: +Z is up. The calm water surface is the plane z = surface.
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
// integrator's step.
//
// Velocity derivative (fork change 15). The plugin's passive_dvel adds the derivative of the velocity
// part (effects 2 and 3) to qDeriv, which MuJoCo's implicit and implicitfast integrators use to solve
// (M - h qDeriv) qacc = qfrc (h = opt.timestep, engine_forward.c, mj_implicitSkip): there a linear drag c
// on a body of mass m is stable for any h c / m, and the step's steady state is the drag law's. Euler
// and RK4 do not read qDeriv, so with them the forces stay explicit, and a stiff damping on a light
// body needs a time step below mass / (D_l + 2 * D_q * |nu_r|). Per body, in the world frame and at the
// body's centre of mass xipos, D = d[F; T_com] / d[v_com; omega], the derivative of the wrench of
// effects 2 and 3 with respect to the velocity of the centre of mass and the angular velocity
// (hydroVelocityDerivative, hydroComDerivative); mjd_addBodyVelDeriv adds J^T D J to qDeriv, with J
// the body's centre-of-mass Jacobian. D is computed again from the current state, the same way compute
// gets it. The water's velocity (the current and the orbital velocity of the waves) does not depend on
// the body's, so it is held fixed; buoyancy and the Froude-Krylov force depend on the pose and the time
// only and stay explicit.
//
// Waves. The attributes `waves` and `wave_zones` add linear (Airy) waves, each confined to a wave zone
// (the model, the formulas and the layout of the numbers are in hydro_world.c, "Waves"). Where a wave zone
// reaches the centre of buoyancy p, the waves change the three effects there:
//   - the submerged fraction s uses the wave surface eta at p instead of `surface`;
//   - the water's velocity v_c is the current plus the orbital velocity u_w of the waves at p;
//   - the Froude-Krylov force F_FK = rho * V * s * a_w acts at p (a_w: the orbital acceleration at p),
//     with its torque (R c) x F_FK about x.
// Outside every wave zone (and in a zone that no wave names), and without the two attributes, the forces
// are those of calm water, bit for bit.
//
// Water bodies (fork change 19). The attribute `surfaces` replaces the one flat surface by several bodies of
// water, each a mean surface height and a region of terrain cells (hydro_surfaces.c has the model, and the
// layout of the numbers). The centre of buoyancy p is in the body that holds (p_x, p_y): that body's mean
// surface is `surface` for the submerged fraction and the waves. Where no body holds p there is no
// buoyancy (the damping and the added mass are not water forces here: they stay as they are in every
// state), and no wave. A world instance chooses the body of each geom in hydro_world.c. Without the
// attribute the forces are those of one flat surface, bit for bit.
//
// World mode. An instance that no body names and that sets only the water attributes (and `density`
// explicitly) is a world instance: it acts on every moving body of the model and computes each body's
// buoyancy and drag from the body's own colliding geoms, with MuJoCo's ellipsoid fluid model and the
// exact volume of each geom under the surface (hydro_world.c). A body that carries an instance of its
// own is skipped by the world instance and keeps the per-body model above exactly.
//
// Memory and threads. An instance's parsed config lives in one block that init allocates and destroy
// frees (its waves are a second block, its water bodies a third and a world instance's geometry cache
// a fourth, all owned by the first; init's temporary lists of the wave numbers are freed before it returns). compute only reads
// those blocks and the model, and writes only to the mjData it is given, so different mjData of one
// model can be stepped from different threads; the same holds for passive_dvel. Neither allocates
// (mj_applyFT and mjd_addBodyVelDeriv use the mjData stack).

#include <stddef.h>
#include <stdint.h>

#include <mujoco/mujoco.h>
#include "hydrodynamics.h"
#include "hydro_surfaces.h"
#include "hydro_world.h"

#define HYDRO_PLUGIN_NAME "robosim.hydrodynamics"

// Config attributes. Each is a plain MJCF config value of the plugin instance:
//   <config key="density" value="1025"/>
// Numbers are written separated by spaces. A missing or empty attribute keeps its default.
//
//   water (the same value on every instance that should see the same water; a world instance has only
//   these, and must set density):
//     density          kg/m^3  (one number, > 0, default 1000)
//     surface          m       world height of the calm water surface (default 0); not read when `surfaces` is set
//     current          m/s     world-frame water velocity, 3 numbers (default 0 0 0)
//     waves                    7 numbers per wave: zone a [m] k [rad/m] omega [rad/s] dx dy phase [rad]
//                              (default none: calm water); see hydro_world.c, "Waves"
//     wave_zones               per zone: fade [m] nPieces, per piece nCorners x1 y1 ... [m], nEdges, per
//                              edge x1 y1 x2 y2 [m] (default none); see hydro_world.c, "Waves"
//     surfaces                 water bodies: x0 y0 cell columns rows, then per body level nRuns and per run
//                              row column count (default none: one flat surface at `surface`); see
//                              hydro_surfaces.c
//   body:
//     volume           m^3     displaced volume of the fully submerged body (>= 0, default 0: no buoyancy)
//     buoyancy_center  m       centre of buoyancy in the body frame, 3 numbers (default 0 0 0)
//     height           m       vertical extent of the body (> 0, required when volume > 0)
//     linear_damping   6 numbers >= 0: surge sway heave [N s/m], roll pitch yaw [N m s/rad]
//     quadratic_damping 6 numbers >= 0: surge sway heave [N s^2/m^2], roll pitch yaw [N m s^2/rad^2]
//     added_mass       6 numbers >= 0: surge sway heave [kg], roll pitch yaw [kg m^2]
static const char* const kAttributes[] = {
  "density", "surface", "current", "waves", "wave_zones", "surfaces",
  "volume", "buoyancy_center", "height",
  "linear_damping", "quadratic_damping", "added_mass",
};
enum {
  kNumAttributes = sizeof(kAttributes) / sizeof(kAttributes[0]),
  // the first entries of kAttributes: density, surface, current, waves, wave_zones, surfaces
  kNumWaterAttributes = 6,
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
  HydroWaves* waves;  // the waves, NULL for calm water
  HydroSurfaces* surfaces;  // the water bodies, NULL for one flat surface (fork change 19)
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

// Reads the attribute `key` as a list of any length: *count receives the number of numbers and *values a
// block that holds them, which the caller frees with mju_free (NULL for a missing or empty attribute).
// Returns 0 on success and -1 on malformed text, after a warning that names the number at fault by its
// place (the lists are long, so the text itself is not repeated).
static int hydroReadList(const mjModel* m, int instance, const char* key, int* count, mjtNum** values) {
  *count = 0;
  *values = NULL;
  const char* text = mj_getPluginConfig(m, instance, key);
  if (!text) return 0;

  // the numbers are the runs of characters between blanks
  int n = 0;
  for (const char* p = text; *p != '\0';) {
    while (hydroIsSpace(*p)) p++;
    if (*p == '\0') break;
    n++;
    while (*p != '\0' && !hydroIsSpace(*p)) p++;
  }
  if (n == 0) return 0;

  mjtNum* list = (mjtNum*)mju_malloc(sizeof(mjtNum) * (size_t)n);
  if (!list) {
    mju_warning(HYDRO_PLUGIN_NAME " instance '%s': could not allocate memory", hydroInstanceName(m, instance));
    return -1;
  }
  const char* p = text;
  for (int i = 0; i < n; i++) {
    while (hydroIsSpace(*p)) p++;
    if (!hydroParseNumber(&p, list + i)) {
      mju_warning(HYDRO_PLUGIN_NAME " instance '%s': attribute '%s': number %d of %d is not a finite number",
                  hydroInstanceName(m, instance), key, i + 1, n);
      mju_free(list);
      return -1;
    }
  }
  *count = n;
  *values = list;
  return 0;
}

// Reads the attributes `waves` and `wave_zones` into *waves (NULL for calm water). Returns 0 on success;
// on failure it has written a warning that names the attribute and returns -1.
static int hydroReadWaves(const mjModel* m, int instance, HydroWaves** waves) {
  *waves = NULL;
  int nwave, nzone;
  mjtNum* wave;
  mjtNum* zone;
  if (hydroReadList(m, instance, "waves", &nwave, &wave) != 0) return -1;
  if (hydroReadList(m, instance, "wave_zones", &nzone, &zone) != 0) {
    mju_free(wave);
    return -1;
  }
  const int result = hydroWavesCreate(wave, nwave, zone, nzone, hydroInstanceName(m, instance), waves);
  mju_free(wave);
  mju_free(zone);
  return result;
}

// Reads the attribute `surfaces` into *surfaces (NULL when it is not set: one flat surface). Returns 0 on
// success; on failure it has written a warning that names the attribute and returns -1.
static int hydroReadSurfaces(const mjModel* m, int instance, HydroSurfaces** surfaces) {
  *surfaces = NULL;
  int n;
  mjtNum* number;
  if (hydroReadList(m, instance, "surfaces", &n, &number) != 0) return -1;
  if (n == 0) return 0;
  const int result = hydroSurfacesCreate(number, n, hydroInstanceName(m, instance), surfaces);
  mju_free(number);
  return result;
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

// The cross-product matrix [a]x of a, row-major: [a]x b = a x b.
static void hydroCrossMatrix(mjtNum out[9], const mjtNum a[3]) {
  out[0] = 0;     out[1] = -a[2]; out[2] = a[1];
  out[3] = a[2];  out[4] = 0;     out[5] = -a[0];
  out[6] = -a[1]; out[7] = a[0];  out[8] = 0;
}

// K = d tau / d nu_r: the derivative of the body-frame wrench of effects 2 and 3 (computed in
// hydroApplyToBody) with respect to the relative velocity nu_r = [v_r; w_r]. Row-major 6 x 6, rows
// [force; torque], columns [v_r; w_r]. Returns 1 when an entry is not zero.
//   Damping (effect 2), on the diagonal:  d tau_k / d nu_k = -(D_l[k] + 2 D_q[k] |nu_k|)
//     (d(|x| x)/dx = 2 |x|).
//   Added mass (effect 3), by the product rule d(a x b) = da x b + a x db with da x b = -[b]x da, and
//   da1 = A_v dv_r, da2 = A_w dw_r:
//     F   = a1 x w_r              dF/dv_r   = -[w_r]x A_v            dF/dw_r   = [a1]x
//     tau = a1 x v_r + a2 x w_r   dtau/dv_r = [a1]x - [v_r]x A_v    dtau/dw_r = [a2]x - [w_r]x A_w
static int hydroVelocityDerivative(const HydroInstance* h, const mjtNum nu[6], mjtNum K[36]) {
  const mjtNum* v = nu;
  const mjtNum* w = nu + 3;
  const mjtNum* av = h->added_mass;
  const mjtNum* aw = h->added_mass + 3;
  const mjtNum a1[3] = {av[0] * v[0], av[1] * v[1], av[2] * v[2]};
  const mjtNum a2[3] = {aw[0] * w[0], aw[1] * w[1], aw[2] * w[2]};
  mjtNum cross_w[9], cross_v[9], cross_a1[9], cross_a2[9];
  hydroCrossMatrix(cross_w, w);
  hydroCrossMatrix(cross_v, v);
  hydroCrossMatrix(cross_a1, a1);
  hydroCrossMatrix(cross_a2, a2);

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      K[6*i + j] = -cross_w[3*i + j] * av[j];
      K[6*i + 3 + j] = cross_a1[3*i + j];
      K[6*(3 + i) + j] = cross_a1[3*i + j] - cross_v[3*i + j] * av[j];
      K[6*(3 + i) + 3 + j] = cross_a2[3*i + j] - cross_w[3*i + j] * aw[j];
    }
  }
  for (int k = 0; k < 6; k++) {
    K[7*k] -= h->linear[k] + 2 * h->quadratic[k] * hydroAbs(nu[k]);
  }

  for (int k = 0; k < 36; k++) {
    if (K[k] != 0) return 1;
  }
  return 0;
}

// D = df/dV from K: the derivative of the world-frame wrench f = [F; T_com] at the centre of mass with
// respect to V = [v_com; omega] (see "Velocity derivative" at the top of this file).
// With R = xmat and r = xipos - xpos, the body frame origin moves with v_com + omega x (-r), so
//   nu_r = T V - [R^T v_c; 0],   T = [R^T, R^T [r]x; 0, R^T]
// (v_c, the water's velocity, does not depend on V). The wrench tau at x in the body frame is, at the
// centre of mass in the world frame, F = R tau_F and T_com = R tau_T - r x F, that is f = T^T tau.
// So D = T^T K T.
static void hydroComDerivative(const mjtNum rot[9], const mjtNum r[3], const mjtNum K[36], mjtNum D[36]) {
  mjtNum cross_r[9];
  hydroCrossMatrix(cross_r, r);

  // T, row-major; R^T[i][j] = rot[3*j + i]
  mjtNum T[36];
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      mjtNum shift = 0;
      for (int k = 0; k < 3; k++) shift += rot[3*k + i] * cross_r[3*k + j];
      T[6*i + j] = rot[3*j + i];
      T[6*i + 3 + j] = shift;
      T[6*(3 + i) + j] = 0;
      T[6*(3 + i) + 3 + j] = rot[3*j + i];
    }
  }

  // KT = K T, then D = T^T KT
  mjtNum KT[36];
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 6; j++) {
      mjtNum sum = 0;
      for (int k = 0; k < 6; k++) sum += K[6*i + k] * T[6*k + j];
      KT[6*i + j] = sum;
    }
  }
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 6; j++) {
      mjtNum sum = 0;
      for (int k = 0; k < 6; k++) sum += T[6*k + i] * KT[6*k + j];
      D[6*i + j] = sum;
    }
  }
}

// The water at one body, and the body's velocity relative to it: lever = R c (the centre of buoyancy p =
// x + lever), *level the surface height at p, nu = nu_r ordered surge sway heave roll pitch yaw. Where a
// wave zone reaches p, the wave surface there and the current plus the orbital velocity (orbital_accel:
// the orbital acceleration at p); otherwise the calm surface and the current. Returns 1 in a wave zone
// that moves the water at p, and 0 otherwise (orbital_accel is then not set). With water bodies (fork
// change 19) the surface is the mean surface of the body that holds p; *wet is 0 when no body does (then
// *level is not a surface, and there are no waves at p), and 1 otherwise.
static int hydroRelativeVelocity(const mjModel* m, const mjData* d, const HydroInstance* h, int body,
                                 mjtNum lever[3], mjtNum* level, int* wet, mjtNum orbital_accel[3], mjtNum nu[6]) {
  const mjtNum* pos = d->xpos + 3*body;
  const mjtNum* rot = d->xmat + 9*body;

  // velocity of the body frame origin in the body frame; mj_objectVelocity orders it [angular; linear]
  mjtNum velocity[6];
  mj_objectVelocity(m, d, mjOBJ_XBODY, body, velocity, /*flg_local=*/1);

  mju_mulMatVec3(lever, rot, h->center);
  const mjtNum point[3] = {pos[0] + lever[0], pos[1] + lever[1], pos[2] + lever[2]};
  mjtNum mean = h->surface;
  *wet = h->surfaces == NULL || hydroSurfaceAt(h->surfaces, point[0], point[1], &mean);
  *level = mean;
  mjtNum water[3], orbital[3];
  int moving = 0;
  if (h->waves && *wet) {
    moving = hydroWaveAt(h->waves, mean, d->time, point, level, NULL, orbital, orbital_accel);
    if (moving) {
      for (int k = 0; k < 3; k++) water[k] = h->current[k] + orbital[k];
    }
  }

  mjtNum current[3];
  mju_mulMatTVec3(current, rot, moving ? water : h->current);
  for (int k = 0; k < 3; k++) {
    nu[k] = velocity[3 + k] - current[k];
    nu[3 + k] = velocity[k];
  }
  return moving;
}

// Adds the force and torque on one body to qfrc_passive.
static void hydroApplyToBody(const mjModel* m, mjData* d, const HydroInstance* h, int body) {
  const mjtNum* pos = d->xpos + 3*body;
  const mjtNum* rot = d->xmat + 9*body;

  mjtNum lever[3], level, orbital_accel[3], nu[6];
  int wet;
  const int moving = hydroRelativeVelocity(m, d, h, body, lever, &level, &wet, orbital_accel, nu);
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
  // frame origin, where the other forces act; in a wave with the Froude-Krylov force
  // rho V s a_w = -magnitude a_w, at the same point
  if (h->volume > 0 && wet) {
    mjtNum s = hydroSubmergedFraction(pos[2] + lever[2], level, h->height);
    mjtNum magnitude = -h->density * h->volume * s;
    mjtNum buoyancy[3] = {
      magnitude * m->opt.gravity[0], magnitude * m->opt.gravity[1], magnitude * m->opt.gravity[2]
    };
    if (moving) {
      for (int k = 0; k < 3; k++) buoyancy[k] -= magnitude * orbital_accel[k];
    }
    mju_cross(cross, lever, buoyancy);
    for (int k = 0; k < 3; k++) {
      world_force[k] += buoyancy[k];
      world_torque[k] += cross[k];
    }
  }

  mj_applyFT(m, d, world_force, world_torque, pos, body, d->qfrc_passive);
}

// Adds the derivative of the velocity wrench of one body (effects 2 and 3) to qDeriv, see "Velocity
// derivative" at the top of this file. Nothing when it is zero (no damping and no added mass).
static void hydroBodyDerivative(const mjModel* m, mjData* d, const HydroInstance* h, int body) {
  mjtNum lever[3], level, orbital_accel[3], nu[6];
  int wet;
  (void)hydroRelativeVelocity(m, d, h, body, lever, &level, &wet, orbital_accel, nu);

  mjtNum K[36];
  if (!hydroVelocityDerivative(h, nu, K)) return;

  const mjtNum* pos = d->xpos + 3*body;
  const mjtNum* com = d->xipos + 3*body;
  const mjtNum r[3] = {com[0] - pos[0], com[1] - pos[1], com[2] - pos[2]};
  mjtNum D[36];
  hydroComDerivative(d->xmat + 9*body, r, K, D);
  mjd_addBodyVelDeriv(m, d, body, D);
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
  h->waves = NULL;
  h->surfaces = NULL;
  h->world = NULL;
  if (hydroReadConfig(m, instance, h) != 0 || hydroReadWaves(m, instance, &h->waves) != 0) {
    mju_free(h);
    return -1;
  }
  if (hydroReadSurfaces(m, instance, &h->surfaces) != 0) {  // hydroSurfacesCreate has written the warning
    hydroWavesDestroy(h->waves);
    mju_free(h);
    return -1;
  }
  if (world_mode) {
    h->world = hydroWorldCreate(m, instance, hydroInstanceName(m, instance), h->density, h->surface, h->current,
                                h->waves, h->surfaces);
    if (!h->world) {  // hydroWorldCreate has written the warning
      hydroSurfacesDestroy(h->surfaces);
      hydroWavesDestroy(h->waves);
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
  hydroSurfacesDestroy(h->surfaces);
  hydroWavesDestroy(h->waves);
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

// Called in every mjd_passive_vel (fork change 15), for example by the implicit integrators after
// mj_passive with the same positions and velocities. Adds d qfrc_passive / d qvel of the velocity forces
// to qDeriv.
static void hydroPassiveDvel(const mjModel* m, mjData* d, int instance) {
  const HydroInstance* h = (const HydroInstance*)d->plugin_data[instance];
  if (h->world) hydroWorldDerivative(m, d, h->world);
  for (int i = 0; i < h->nbody; i++) {  // none for a world instance
    hydroBodyDerivative(m, d, h, h->body[i]);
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
  plugin.passive_dvel = hydroPassiveDvel;

  mjp_registerPlugin(&plugin);
}
