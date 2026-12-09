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

// World mode of "robosim.hydrodynamics": water forces on every moving body of the model, computed from
// the colliding geoms of each body. A body needs no configuration: the geoms are its volume.
//
// Which bodies and geoms
//   A body is acted on when it is not welded to the world (body_weldid != 0), is not a mocap body, and
//   does not carry an instance of this plugin itself (such a body keeps the per-body model of
//   hydrodynamics.c). Of its geoms, the colliding ones count (geom_contype or geom_conaffinity not 0);
//   visual-only geoms do not.
//
// What acts on one geom (g = opt.gravity, rho = water density, z = world height)
//   V_sub  the volume of the geom under the water surface, and c its centroid (see "Submerged volume"
//          below). In calm water the surface is the plane z = surface. Where a wave zone reaches the
//          geom origin p, it is the tangent plane of the wave surface at (p_x, p_y): the plane through
//          (p_x, p_y, eta) with the normal (-d eta/dx, -d eta/dy, 1) (see "Waves" below).
//   1. Buoyancy.  F_b = -rho * V_sub * g, at c. It points against gravity.
//      In a wave also the Froude-Krylov force F_FK = rho * V_sub * a_w, at c, with a_w the orbital
//      acceleration of the water at c: the pressure gradient of the undisturbed wave over the submerged
//      volume (Newman, "Marine Hydrodynamics", 1977, ch. 6.15 and 6.18). The diffraction part of the
//      exciting force and the radiation (the added mass's own inertia, wave damping) are not modelled.
//   2. Drag and the added-mass Coriolis terms, from MuJoCo's own ellipsoid fluid model
//      (engine_passive.c: mj_ellipsoidFluidModel, mj_addedMassForces, mj_viscousForces) with the
//      viscosity term set to 0: the geom is replaced by the ellipsoid with the semi-axes of
//      mju_geomSemiAxes (engine_util_misc.c), the velocity is the geom's velocity relative to the water
//      (the water's velocity is subtracted: the current, plus the orbital velocity u_w at c in a wave),
//      and the density is the water's. The coefficients (blunt, slender,
//      angular drag, Kutta lift, Magnus lift) and the virtual mass and inertia are the geom's own
//      geom_fluid when it has any (fluidshape="ellipsoid"). A geom without them gets MuJoCo's default
//      coefficients and the virtual mass and inertia that MuJoCo's setFluid (engine_setconst.c) would
//      compute for it. The added-mass inertia (-A d(nu)/dt) is not applied, only the Coriolis terms,
//      like MuJoCo itself does. There is no Stokes term (no viscosity is configured).
//      All of it is scaled by the submerged fraction V_sub / V of the geom.
//   The forces of the geoms of a body are summed and applied to the body once, with mj_applyFT.
//
// Velocity derivative (fork change 15). hydroWorldDerivative, called from the plugin's passive_dvel,
// adds the derivative of effect 2 with respect to the body velocity to qDeriv, which the implicit and
// implicitfast integrators solve with (see "Velocity derivative" in hydrodynamics.c). Per geom it is
// the derivative of the same lift, drag and added-mass terms (written after mjd_ellipsoidFluid,
// engine_derivative.c, from this file's force formulas), with the water density, the velocity of the
// water and the submerged fraction held fixed, moved from the geom origin to the body's centre of mass;
// the geoms of a body are summed and added once, with mjd_addBodyVelDeriv. Buoyancy and the
// Froude-Krylov force depend on position and time only and stay explicit; a geom above the water adds
// nothing.
//
// Ropes (fork change 17). A rope (a flex of dim 1, a flexcomp dim="1") has no geoms, so the water acts on
// it through hydro_flex.c: buoyancy, the Froude-Krylov force and drag per edge half, on the body of each
// vertex, and the same velocity derivative. hydroWorldCompute and hydroWorldDerivative call it after the
// geoms; a model without a rope has no rope elements and gets exactly the forces it had before.
//
// Water bodies (fork change 19). The attribute `surfaces` replaces the one flat surface under the whole world
// by several bodies of water, each a mean surface height and a region of cells of the terrain (hydro_surfaces.c
// has the model and the layout of the numbers). A geom is in the body that holds the centre of its volume
// (the polyhedron's centroid, or the origin of an ellipsoid or sphere), taken at the geom's own pose, not
// at the centroid of its submerged part: the choice does not depend on the water, so it is the same for the
// buoyancy, the drag and their derivative. The geom is then clipped by that body's mean surface (the plane
// z = level, or the tangent plane of the waves over it) as without bodies; the part of the geom that
// hangs over the edge of the body is not cut off. A geom whose centre is on dry ground or off the grid
// gets no water forces at all, however much of it reaches over a body. The waves, their depth decay and
// the ropes take the same level. The density and the current are the world instance's, one for all bodies.
// Without the attribute nothing here is read and the forces are those of one flat surface, bit for bit.
//
// Submerged volume
//   Sphere and ellipsoid: exact. The ellipsoid is the image of the unit ball under x = p + R S u, so the
//   plane of the surface becomes a plane in u, the submerged part is a spherical cap, and the cap's
//   volume and centroid are closed forms: with h the signed distance of the plane from the ball's
//   centre, volume fraction (2 + 3h - h^3) / 4 and centroid -3 (1 - h)^2 / (4 (2 - h)) along the normal.
//   Box and mesh: exact for the polyhedron. A box is a polyhedron; a mesh is its convex hull (the hull
//   MuJoCo collides with, from mesh_graph). The polyhedron is clipped by the plane and the volume and
//   centroid are the sums of signed tetrahedra whose apex is on the plane: the cap that closes the
//   clipped solid lies in the plane, so its tetrahedra have no volume and it need not be built. A
//   tilted plane (a wave) is clipped the same way in the plane's own frame (z along its normal).
//   Cylinder and capsule: a fixed polyhedron approximates the shape (kSides sides, kRings rings per
//   hemisphere), clipped the same way. The polyhedron is inscribed, so it is a little smaller than the
//   shape; the submerged volume is the shape's volume times the clipped part of the polyhedron
//   (V_sub = V * clipped / polyhedron volume), so a fully submerged geom has exactly its volume, and
//   the approximation only shapes the transition.
//   A geom that is wholly under or wholly above the surface is found with its bounding sphere and costs
//   no clipping.
//
// Waves (the attributes `waves` and `wave_zones`; the contract of the plan 2026-11-29 "implicit water
// drag and waves", "Plugin wave config")
//   Linear (Airy) deep-water waves, a sum of components, each confined to a wave zone (Newman, "Marine
//   Hydrodynamics", 1977, ch. 6.2-6.3; DNV-RP-C205, 2010, sec. 3.2.2). For a point (x, y, z) at the
//   time t (d->time) and the mean surface height s (`surface`):
//     zone envelope  e = 0 outside all the zone's pieces (convex polygons); inside, with D the distance
//                    from (x, y) to the nearest of the zone's boundary edges, u = clamp(D / fade, 0, 1)
//                    and e = u^2 (3 - 2u). The zone's waves rise from 0 at its edge to their full
//                    height at the distance `fade` inside it.
//     phase          theta = k (dx x + dy y) - omega t + phi, per component (a, k, omega, (dx, dy), phi)
//     elevation      eta = s + sum e a cos(theta)
//     slope          grad eta = sum e (-a k sin(theta)) (dx, dy); the envelope's own gradient is left out
//                    (it varies over one wavelength or more)
//     depth decay    f = exp(k min(z - s, 0)); 1 above the mean surface
//     velocity       u_w = sum e a omega f (dx cos(theta), dy cos(theta), sin(theta))
//     acceleration   a_w = sum e a omega^2 f (dx sin(theta), dy sin(theta), -cos(theta))
//   The sum runs once per geom for the surface (at the geom origin) and once more for the water's
//   motion (at the centroid c) when the geom is under water, never per polyhedron vertex. Outside every
//   wave zone (and in a zone that no wave names) none of this is used: the forces are those of calm
//   water, bit for bit.
//
//   Layout of the numbers (MuJoCo world frame, separated by blanks):
//     waves       7 per component: zone a k omega dx dy phi, with zone the 0-based index into
//                 wave_zones and (dx, dy) the unit direction of travel
//     wave_zones  per zone: fade nPieces, then per piece nCorners x1 y1 ... xn yn (convex,
//                 counter-clockwise seen from +z), then nEdges, then per edge x1 y1 x2 y2 (the edges of
//                 the pieces' union boundary)
//
// Memory and threads. hydroWorldCreate allocates the cache of every geom once (the polyhedra too), and
// hydroWavesCreate the waves once. hydroWorldCompute, hydroWorldDerivative and hydroWaveAt allocate
// nothing (mj_applyFT and mjd_addBodyVelDeriv use the mjData stack), read only the caches and the model,
// and write only the mjData they are given or their outputs.

#include <stddef.h>
#include <stdint.h>

#include <mujoco/mujoco.h>
#include "hydro_drag.h"
#include "hydro_flex.h"
#include "hydro_surfaces.h"
#include "hydro_world.h"

_Static_assert(sizeof(mjtNum) == sizeof(uint64_t), "hydroSqrt reads the bits of an mjtNum as a 64-bit integer");

// Resolution of the polyhedra that approximate a cylinder and a capsule: the sides of a ring, and the
// rings per hemisphere of a capsule (the equator ring not counted). These are numerical resolutions,
// not physical values; the error they leave is measured in README.md.
enum { kSides = 24, kRings = 6, kMaxPoints = 2 * kRings + 2 };

// MuJoCo's default fluidcoef (the geom attribute): blunt drag, slender drag, angular drag, Kutta lift,
// Magnus lift. user_init.c:151-155 (mjs_defaultGeom), documented in XMLreference.rst (geom, fluidcoef).
// Not static: the rope elements of hydro_flex.c use them too (hydro_drag.h).
const mjtNum kDefaultCoef[5] = {0.5, 0.25, 1.5, 1.0, 1.0};

// The smallest denominator of the added-mass formulas, as in engine_setconst.c:196.
static const mjtNum kBoundEps = 1e-14;


//---------------------------------- the cache ------------------------------------------------------

// Everything that does not change while stepping, for one geom. The polyhedron (if the geom has one)
// lives in the same block as the geoms.
typedef struct {
  int geom;               // geom id
  int body;               // id of the geom's body
  mjtNum axes[3];         // semi-axes of the ellipsoid that stands in for the geom (mju_geomSemiAxes)
  mjtNum volume;          // volume of the geom
  mjtNum bound;           // radius of a sphere about the geom frame origin that contains the geom
  mjtNum scale;           // geom_fluid[0]: scales the drag forces, 1 for a geom without geom_fluid
  mjtNum coef[5];         // blunt, slender, angular drag, Kutta lift, Magnus lift
  mjtNum vmass[3];        // virtual mass per unit fluid density [m^3]
  mjtNum vinertia[3];     // virtual inertia per unit fluid density [m^5]
  // polyhedron, nface == 0 for an ellipsoid or sphere
  int nvert;
  int nface;
  mjtNum poly_volume;     // volume of the polyhedron
  mjtNum center[3];       // centroid of the polyhedron in the geom frame
  const mjtNum* vert;     // nvert x 3, in the geom frame
  const int* face;        // nface x 3 vertex ids, counter-clockwise seen from outside
} HydroGeom;

struct HydroWorld {
  mjtNum density;
  mjtNum surface;
  mjtNum current[3];
  const HydroWaves* waves;  // NULL for calm water; owned by the plugin instance
  const HydroSurfaces* surfaces;  // NULL for one flat surface; owned by the plugin instance (fork change 19)
  int ngeom;
  HydroGeom* geom;        // ordered by body, in the same block as the world
  int nflex;              // the rope elements (hydro_flex.c), in the same block as the world
  HydroFlexElem* flex;
};

// One wave component.
typedef struct {
  mjtNum amplitude;       // a [m]
  mjtNum wavenumber;      // k [rad/m]
  mjtNum frequency;       // omega [rad/s]
  mjtNum direction[2];    // (dx, dy), the unit direction of travel in the world plane
  mjtNum phase;           // phi [rad]
} HydroWave;

// One wave zone and its components. The arrays live in the block of the waves.
typedef struct {
  mjtNum fade;            // distance from the boundary at which the waves reach their full height [m]
  mjtNum box[4];          // bounding box of the pieces: x min, y min, x max, y max
  int npiece;
  const int* ncorner;     // npiece corner counts
  const mjtNum* corner;   // x y of every corner, piece after piece, counter-clockwise seen from +z
  int nedge;
  const mjtNum* edge;     // nedge x (x1 y1 x2 y2), the boundary of the pieces' union
  int nwave;
  const HydroWave* wave;  // the components of this zone, in the order of the attribute
} HydroWaveZone;

struct HydroWaves {
  int nzone;
  const HydroWaveZone* zone;  // in the same block as the waves
};


//---------------------------------- small math -----------------------------------------------------

// No C library: the library is built freestanding, and MuJoCo's mju_sqrt, mju_sin, mju_cos, mju_exp and
// mju_pow are macros for the C library, not exported functions.

// Square root of x >= 0. The exponent of the first guess is halved in the bits of the double (within 4%
// of the root), four Newton steps then converge to the last bit.
static mjtNum hydroSqrt(mjtNum x) {
  if (!(x > 0)) return 0;
  union { mjtNum d; uint64_t u; } bits;
  bits.d = x;
  bits.u = (bits.u >> 1) + UINT64_C(0x1FF8000000000000);
  mjtNum r = bits.d;
  for (int i = 0; i < 4; i++) r = 0.5 * (r + x / r);
  return r;
}

// Fifth root of q > 0, by Newton's method from `guess` > 0 (a number of the size of the root).
static mjtNum hydroFifthRoot(mjtNum q, mjtNum guess) {
  mjtNum r = guess;
  for (int i = 0; i < 200; i++) {
    mjtNum next = (4 * r + q / (r * r * r * r)) / 5;
    mjtNum change = next > r ? next - r : r - next;
    r = next;
    if (change <= 1e-15 * r) break;
  }
  return r;
}

static mjtNum hydroMax(mjtNum a, mjtNum b) { return a > b ? a : b; }
static mjtNum hydroMin(mjtNum a, mjtNum b) { return a < b ? a : b; }
static mjtNum hydroAbs(mjtNum a) { return a < 0 ? -a : a; }

// The cross-product matrix [a]x of a, row-major: [a]x b = a x b.
static void hydroCrossMatrix(mjtNum out[9], const mjtNum a[3]) {
  out[0] = 0;     out[1] = -a[2]; out[2] = a[1];
  out[3] = a[2];  out[4] = 0;     out[5] = -a[0];
  out[6] = -a[1]; out[7] = a[0];  out[8] = 0;
}

// cos(angle) and sin(angle), from MuJoCo's exported mju_axisAngle2Quat: the quaternion of the turn by
// 2 * angle about z is (cos(angle), 0, 0, sin(angle)) (engine_util_spatial.c, which halves the angle
// exactly and calls the C library's sin and cos, so the results are those of the C library that MuJoCo
// was built with; the shipped macOS build calls its sincos, see README.md for the accuracy).
static void hydroSinCos(mjtNum angle, mjtNum* sine, mjtNum* cosine) {
  static const mjtNum z_axis[3] = {0, 0, 1};
  mjtNum quat[4];
  mju_axisAngle2Quat(quat, z_axis, 2 * angle);
  *cosine = quat[0];
  *sine = quat[3];
}

// 2^n for -1022 <= n <= 1023, made in the bits of the double.
static mjtNum hydroPow2(int n) {
  union { mjtNum d; uint64_t u; } bits;
  bits.u = (uint64_t)(n + 1023) << 52;
  return bits.d;
}

// e^x. The reduction of Cody and Waite, "Software Manual for the Elementary Functions", 1980, ch. 6:
// x = n ln2 + r with n the integer nearest x / ln2 and |r| <= ln2 / 2, where ln2 is split into a high
// part whose low 32 bits are 0 (so n * ln2_hi is exact for |n| < 2^20) and the rest (the constants of
// fdlibm's e_exp.c). Then e^r by its Taylor series to the term r^13 / 13!, whose remainder is below
// 6e-18 relative for |r| <= ln2 / 2, in Horner's form, and e^x = e^r 2^n with 2^n in two factors so
// that each is a normal double down to the subnormal results. The error against the C library's exp is
// measured in README.md.
static mjtNum hydroExp(mjtNum x) {
  static const mjtNum ln2_hi = 6.93147180369123816490e-01;
  static const mjtNum ln2_lo = 1.90821492927058770002e-10;
  static const mjtNum inv_ln2 = 1.44269504088896338700e+00;
  static const mjtNum coef[14] = {
    1.0, 1.0, 1.0 / 2, 1.0 / 6, 1.0 / 24, 1.0 / 120, 1.0 / 720, 1.0 / 5040, 1.0 / 40320, 1.0 / 362880,
    1.0 / 3628800, 1.0 / 39916800, 1.0 / 479001600, 1.0 / 6227020800.0,
  };
  if (x != x) return x;      // NaN
  if (x < -746) return 0;    // below half the smallest subnormal double
  if (x > 710) x = 710;      // e^710 is already beyond the largest double: the product below is infinite
  const mjtNum t = x * inv_ln2;
  const int n = (int)(t < 0 ? t - 0.5 : t + 0.5);
  const mjtNum r = (x - n * ln2_hi) - n * ln2_lo;
  mjtNum p = coef[13];
  for (int i = 12; i >= 0; i--) p = p * r + coef[i];
  const int half = n / 2;  // n is in [-1076, 1024], so both factors are in [-538, 512]
  return p * hydroPow2(half) * hydroPow2(n - half);
}


//---------------------------------- waves ----------------------------------------------------------

// Twice the signed area of the polygon of n corners (x y pairs): positive when it is counter-clockwise.
// The corners are taken relative to the first one, which keeps the rounding small far from the origin.
static mjtNum hydroPolygonArea(const mjtNum* corner, int n) {
  mjtNum area = 0;
  for (int i = 1; i + 1 < n; i++) {
    const mjtNum ax = corner[2 * i] - corner[0], ay = corner[2 * i + 1] - corner[1];
    const mjtNum bx = corner[2 * i + 2] - corner[0], by = corner[2 * i + 3] - corner[1];
    area += ax * by - ay * bx;
  }
  return area;
}

// Reads the count at number[*at] and moves *at behind it: a whole number of at least `least` and at most
// `n` (no count can be larger than the numbers there are). Returns 0 on success and -1 when there is no
// number left or it is not such a count.
static int hydroReadCount(const mjtNum* number, int n, int* at, int least, int* count) {
  if (*at >= n) return -1;
  const mjtNum x = number[(*at)++];
  if (!(x >= least && x <= n)) return -1;
  const int whole = (int)x;
  if (whole != x) return -1;
  *count = whole;
  return 0;
}

// Walks the numbers of `wave_zones`. Without `zones` it only checks them and counts the zones, pieces,
// corners and edges; with `zones` it also fills them, taking the arrays from *ncorner, *corner and *edge
// (and moving those on). Returns NULL on success, or the reason why the numbers are malformed, with
// *nzone the index of the zone it is about.
static const char* hydroWalkZones(const mjtNum* number, int n, int* nzone, int* npiece, int* ncorners,
                                  int* nedges, HydroWaveZone* zones, int** ncorner, mjtNum** corner,
                                  mjtNum** edge) {
  *nzone = *npiece = *ncorners = *nedges = 0;
  int at = 0;
  while (at < n) {
    HydroWaveZone* zone = zones ? zones + *nzone : NULL;
    const mjtNum fade = number[at++];
    if (!(fade > 0)) return "the fade length (its first number) must be greater than 0";
    int pieces;
    if (hydroReadCount(number, n, &at, 1, &pieces) != 0) {
      return "the piece count (its second number) must be a whole number of at least 1";
    }
    if (zone) {
      zone->fade = fade;
      zone->npiece = pieces;
      zone->ncorner = *ncorner;
      zone->corner = *corner;
      zone->box[0] = zone->box[2] = number[at + 1];
      zone->box[1] = zone->box[3] = number[at + 2];
    }
    for (int p = 0; p < pieces; p++) {
      int corners;
      if (hydroReadCount(number, n, &at, 3, &corners) != 0) {
        return "the corner count of a piece must be a whole number of at least 3";
      }
      if (at + 2 * corners > n) return "the numbers end inside the corners of a piece";
      if (!(hydroPolygonArea(number + at, corners) > 0)) {
        return "a piece is not counter-clockwise seen from +z (its signed area is not positive)";
      }
      if (zone) {
        *(*ncorner)++ = corners;
        for (int i = 0; i < corners; i++) {
          const mjtNum x = number[at + 2 * i], y = number[at + 2 * i + 1];
          zone->box[0] = hydroMin(zone->box[0], x);
          zone->box[1] = hydroMin(zone->box[1], y);
          zone->box[2] = hydroMax(zone->box[2], x);
          zone->box[3] = hydroMax(zone->box[3], y);
          *(*corner)++ = x;
          *(*corner)++ = y;
        }
      }
      at += 2 * corners;
      *ncorners += corners;
      (*npiece)++;
    }
    int edges;
    if (hydroReadCount(number, n, &at, 1, &edges) != 0) {
      return "the boundary edge count (behind the pieces) must be a whole number of at least 1";
    }
    if (at + 4 * edges > n) return "the numbers end inside the boundary edges";
    if (zone) {
      zone->nedge = edges;
      zone->edge = *edge;
      for (int i = 0; i < 4 * edges; i++) *(*edge)++ = number[at + i];
    }
    at += 4 * edges;
    *nedges += edges;
    (*nzone)++;
  }
  return NULL;
}

int hydroWavesCreate(const mjtNum* wave, int nwave, const mjtNum* zone, int nzone, const char* instance_name,
                     HydroWaves** out) {
  *out = NULL;

  // the zones: checked and counted
  int zones, pieces, corners, edges;
  const char* reason = hydroWalkZones(zone, nzone, &zones, &pieces, &corners, &edges, NULL, NULL, NULL, NULL);
  if (reason) {
    mju_warning("robosim.hydrodynamics instance '%s': attribute 'wave_zones', zone %d: %s", instance_name,
                zones, reason);
    return -1;
  }

  // the components: 7 numbers each, the first the index of a zone; a wave of an amplitude of at least 0,
  // a wavenumber and a frequency greater than 0, and a unit direction (a direction of another length
  // would scale the wavenumber along it)
  if (nwave % 7 != 0) {
    mju_warning("robosim.hydrodynamics instance '%s': attribute 'waves' must hold 7 numbers per wave "
                "(zone a k omega dx dy phase), got %d numbers", instance_name, nwave);
    return -1;
  }
  const int ncomponent = nwave / 7;
  for (int i = 0; i < ncomponent; i++) {
    const mjtNum* w = wave + 7 * i;
    const mjtNum index = w[0];
    if (!(index >= 0 && index < zones) || (int)index != index) {
      mju_warning("robosim.hydrodynamics instance '%s': attribute 'waves', wave %d: the zone index %g is not "
                  "one of the %d zones of 'wave_zones'", instance_name, i, index, zones);
      return -1;
    }
    const char* fault = NULL;
    if (!(w[1] >= 0)) fault = "the amplitude a (its second number) must not be negative";
    else if (!(w[2] > 0)) fault = "the wavenumber k (its third number) must be greater than 0";
    else if (!(w[3] > 0)) fault = "the angular frequency omega (its fourth number) must be greater than 0";
    if (fault) {
      mju_warning("robosim.hydrodynamics instance '%s': attribute 'waves', wave %d (%g %g %g %g %g %g %g): %s",
                  instance_name, i, w[0], w[1], w[2], w[3], w[4], w[5], w[6], fault);
      return -1;
    }
    const mjtNum length = hydroSqrt(w[4] * w[4] + w[5] * w[5]);
    if (!(hydroAbs(length - 1) <= 1e-6)) {
      mju_warning("robosim.hydrodynamics instance '%s': attribute 'waves', wave %d: the direction (dx, dy) = "
                  "(%.9g, %.9g) (its fifth and sixth numbers) is of length %.9g, it must be 1 within 1e-6",
                  instance_name, i, w[4], w[5], length);
      return -1;
    }
  }
  if (ncomponent == 0) return 0;  // no waves: calm water

  // one block: the waves, the zones, the components, the corners and edges, the corner counts
  const size_t bytes = sizeof(HydroWaves) + sizeof(HydroWaveZone) * (size_t)zones +
                       sizeof(HydroWave) * (size_t)ncomponent +
                       sizeof(mjtNum) * (2 * (size_t)corners + 4 * (size_t)edges) + sizeof(int) * (size_t)pieces;
  HydroWaves* waves = (HydroWaves*)mju_malloc(bytes);
  if (!waves) {
    mju_warning("robosim.hydrodynamics instance '%s': could not allocate memory", instance_name);
    return -1;
  }
  HydroWaveZone* zone_list = (HydroWaveZone*)(waves + 1);
  HydroWave* component = (HydroWave*)(zone_list + zones);
  mjtNum* corner = (mjtNum*)(component + ncomponent);
  mjtNum* edge = corner + 2 * corners;
  int* ncorner = (int*)(edge + 4 * edges);
  waves->nzone = zones;
  waves->zone = zone_list;
  hydroWalkZones(zone, nzone, &zones, &pieces, &corners, &edges, zone_list, &ncorner, &corner, &edge);

  // the components, grouped by zone, each zone's in the order of the attribute
  int next = 0;
  for (int z = 0; z < zones; z++) {
    zone_list[z].wave = component + next;
    zone_list[z].nwave = 0;
    for (int i = 0; i < ncomponent; i++) {
      const mjtNum* w = wave + 7 * i;
      if ((int)w[0] != z) continue;
      HydroWave* c = component + next++;
      c->amplitude = w[1];
      c->wavenumber = w[2];
      c->frequency = w[3];
      c->direction[0] = w[4];
      c->direction[1] = w[5];
      c->phase = w[6];
      zone_list[z].nwave++;
    }
  }
  *out = waves;
  return 0;
}

void hydroWavesDestroy(HydroWaves* waves) {
  mju_free(waves);
}

// The envelope e of a zone at (x, y), see "Waves" at the top of this file.
static mjtNum hydroEnvelope(const HydroWaveZone* zone, mjtNum x, mjtNum y) {
  if (x < zone->box[0] || y < zone->box[1] || x > zone->box[2] || y > zone->box[3]) return 0;

  // inside a piece: on the left of (or on) each of its edges, the pieces being convex and counter-clockwise
  int inside = 0;
  const mjtNum* corner = zone->corner;
  for (int p = 0; p < zone->npiece && !inside; p++) {
    const int n = zone->ncorner[p];
    inside = 1;
    for (int i = 0; i < n && inside; i++) {
      const mjtNum* a = corner + 2 * i;
      const mjtNum* b = corner + 2 * ((i + 1) % n);
      if ((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]) < 0) inside = 0;
    }
    corner += 2 * n;
  }
  if (!inside) return 0;

  // the squared distance to the nearest boundary edge (a segment)
  mjtNum nearest = -1;
  for (int i = 0; i < zone->nedge; i++) {
    const mjtNum* e = zone->edge + 4 * i;
    const mjtNum ex = e[2] - e[0], ey = e[3] - e[1];
    const mjtNum length2 = ex * ex + ey * ey;
    mjtNum t = length2 > 0 ? ((x - e[0]) * ex + (y - e[1]) * ey) / length2 : 0;
    t = hydroMin(hydroMax(t, 0), 1);
    const mjtNum px = e[0] + t * ex - x, py = e[1] + t * ey - y;
    const mjtNum distance2 = px * px + py * py;
    if (nearest < 0 || distance2 < nearest) nearest = distance2;
  }
  if (nearest >= zone->fade * zone->fade) return 1;
  const mjtNum u = hydroSqrt(nearest) / zone->fade;
  return u * u * (3 - 2 * u);
}

int hydroWaveAt(const HydroWaves* waves, mjtNum surface, mjtNum time, const mjtNum point[3], mjtNum* elevation,
                mjtNum slope[2], mjtNum velocity[3], mjtNum acceleration[3]) {
  const mjtNum x = point[0], y = point[1];
  const mjtNum depth = hydroMin(point[2] - surface, 0);  // the decay is 1 above the mean surface
  const int kinematics = velocity || acceleration;

  int reached = 0;
  mjtNum height = 0, rise[2] = {0, 0}, speed[3] = {0, 0, 0}, accel[3] = {0, 0, 0};
  for (int z = 0; z < waves->nzone; z++) {
    const HydroWaveZone* zone = waves->zone + z;
    if (zone->nwave == 0) continue;  // a zone that no wave names leaves the water calm
    const mjtNum envelope = hydroEnvelope(zone, x, y);
    if (!(envelope > 0)) continue;
    reached = 1;
    for (int i = 0; i < zone->nwave; i++) {
      const HydroWave* w = zone->wave + i;
      const mjtNum theta =
          w->wavenumber * (w->direction[0] * x + w->direction[1] * y) - w->frequency * time + w->phase;
      mjtNum sine, cosine;
      hydroSinCos(theta, &sine, &cosine);
      const mjtNum amplitude = envelope * w->amplitude;
      height += amplitude * cosine;
      const mjtNum steepness = -amplitude * w->wavenumber * sine;
      rise[0] += steepness * w->direction[0];
      rise[1] += steepness * w->direction[1];
      if (kinematics) {
        const mjtNum orbit = amplitude * w->frequency * hydroExp(w->wavenumber * depth);  // e a omega f
        const mjtNum orbit_accel = orbit * w->frequency;                                // e a omega^2 f
        speed[0] += orbit * w->direction[0] * cosine;
        speed[1] += orbit * w->direction[1] * cosine;
        speed[2] += orbit * sine;
        accel[0] += orbit_accel * w->direction[0] * sine;
        accel[1] += orbit_accel * w->direction[1] * sine;
        accel[2] -= orbit_accel * cosine;
      }
    }
  }
  if (!reached) return 0;

  if (elevation) *elevation = surface + height;
  if (slope) {
    slope[0] = rise[0];
    slope[1] = rise[1];
  }
  for (int k = 0; k < 3; k++) {
    if (velocity) velocity[k] = speed[k];
    if (acceleration) acceleration[k] = accel[k];
  }
  return 1;
}


//---------------------------------- polyhedra ------------------------------------------------------

// Writes the 12 triangles of the box with half-sizes `size` and its 8 vertices (vertex i has the sign of
// bit 0 in x, bit 1 in y, bit 2 in z).
static void hydroBox(const mjtNum size[3], mjtNum* vert, int* face) {
  for (int i = 0; i < 8; i++) {
    vert[3 * i + 0] = (i & 1) ? size[0] : -size[0];
    vert[3 * i + 1] = (i & 2) ? size[1] : -size[1];
    vert[3 * i + 2] = (i & 4) ? size[2] : -size[2];
  }
  // the six sides as quads (a, b, c, d), counter-clockwise seen from outside: +x -x +y -y +z -z
  static const int quads[6][4] = {
    {1, 3, 7, 5}, {0, 4, 6, 2}, {2, 6, 7, 3}, {0, 1, 5, 4}, {4, 5, 7, 6}, {0, 2, 3, 1},
  };
  for (int q = 0; q < 6; q++) {
    const int* v = quads[q];
    const int tri[6] = {v[0], v[1], v[2], v[0], v[2], v[3]};
    for (int i = 0; i < 6; i++) face[6 * q + i] = tri[i];
  }
}

// A solid of revolution about the z axis: rings (or poles, radius 0) from bottom to top.
typedef struct {
  int npoint;
  mjtNum z[kMaxPoints];
  mjtNum r[kMaxPoints];
  int caps;  // 1: the first and the last point are rings that need a flat cap
} HydroProfile;

// The profile of a cylinder (size = radius, half-height) or a capsule (radius, half-length of the
// cylindrical part). The rings of the hemispheres are at the polar angles j * (pi/2) / kRings.
static void hydroProfile(int type, const mjtNum size[3], HydroProfile* p) {
  const mjtNum radius = size[0], half = size[1];
  if (type == mjGEOM_CYLINDER) {
    p->npoint = 2;
    p->z[0] = -half; p->r[0] = radius;
    p->z[1] = half;  p->r[1] = radius;
    p->caps = 1;
    return;
  }

  // capsule: bottom pole, bottom hemisphere rings from the pole to the equator, top hemisphere rings
  // from the equator to the pole, top pole
  const mjtNum yaxis[3] = {0, -1, 0}, xaxis[3] = {1, 0, 0};
  mjtNum cosine[kRings], sine[kRings];
  for (int j = 0; j < kRings; j++) {
    mjtNum q[4], u[3];
    mju_axisAngle2Quat(q, yaxis, 0.5 * mjPI * j / (mjtNum)kRings);
    mju_rotVecQuat(u, xaxis, q);  // (cos, 0, sin) of the polar angle
    cosine[j] = u[0];
    sine[j] = u[2];
  }
  int n = 0;
  p->z[n] = -(half + radius); p->r[n++] = 0;
  for (int j = kRings - 1; j >= 0; j--) {
    p->z[n] = -(half + radius * sine[j]); p->r[n++] = radius * cosine[j];
  }
  for (int j = 0; j < kRings; j++) {
    p->z[n] = half + radius * sine[j]; p->r[n++] = radius * cosine[j];
  }
  p->z[n] = half + radius; p->r[n++] = 0;
  p->npoint = n;
  p->caps = 0;
}

static void hydroRevolveCounts(const HydroProfile* p, int* nvert, int* nface) {
  *nvert = 0;
  *nface = 0;
  for (int i = 0; i < p->npoint; i++) *nvert += p->r[i] > 0 ? kSides : 1;
  for (int i = 0; i + 1 < p->npoint; i++) {
    *nface += (p->r[i] > 0 && p->r[i + 1] > 0) ? 2 * kSides : kSides;
  }
  if (p->caps) *nface += 2 * (kSides - 2);
}

// Writes the inscribed polyhedron of the profile: kSides vertices per ring, quads between rings (two
// triangles each), a fan between a pole and a ring, a fan from the first vertex for each flat cap.
static void hydroRevolve(const HydroProfile* p, mjtNum* vert, int* face) {
  const mjtNum zaxis[3] = {0, 0, 1}, xaxis[3] = {1, 0, 0};
  mjtNum around[kSides][2];
  for (int k = 0; k < kSides; k++) {
    mjtNum q[4], u[3];
    mju_axisAngle2Quat(q, zaxis, 2 * mjPI * k / (mjtNum)kSides);
    mju_rotVecQuat(u, xaxis, q);
    around[k][0] = u[0];
    around[k][1] = u[1];
  }

  int first[kMaxPoints];
  int nv = 0;
  for (int i = 0; i < p->npoint; i++) {
    first[i] = nv;
    if (p->r[i] > 0) {
      for (int k = 0; k < kSides; k++, nv++) {
        vert[3 * nv + 0] = p->r[i] * around[k][0];
        vert[3 * nv + 1] = p->r[i] * around[k][1];
        vert[3 * nv + 2] = p->z[i];
      }
    } else {
      vert[3 * nv + 0] = 0;
      vert[3 * nv + 1] = 0;
      vert[3 * nv + 2] = p->z[i];
      nv++;
    }
  }

  int nf = 0;
  for (int i = 0; i + 1 < p->npoint; i++) {
    const int lo = first[i], up = first[i + 1];
    const int lo_ring = p->r[i] > 0, up_ring = p->r[i + 1] > 0;
    for (int k = 0; k < kSides; k++) {
      const int k1 = (k + 1) % kSides;
      if (lo_ring && up_ring) {
        const int tri[6] = {lo + k, lo + k1, up + k1, lo + k, up + k1, up + k};
        for (int j = 0; j < 6; j++) face[3 * nf + j] = tri[j];
        nf += 2;
      } else if (!lo_ring) {  // bottom pole
        const int tri[3] = {lo, up + k1, up + k};
        for (int j = 0; j < 3; j++) face[3 * nf + j] = tri[j];
        nf++;
      } else {                // top pole
        const int tri[3] = {lo + k, lo + k1, up};
        for (int j = 0; j < 3; j++) face[3 * nf + j] = tri[j];
        nf++;
      }
    }
  }
  if (p->caps) {
    const int bottom = first[0], top = first[p->npoint - 1];
    for (int k = 1; k + 1 < kSides; k++) {
      const int tri_bottom[3] = {bottom, bottom + k + 1, bottom + k};
      const int tri_top[3] = {top, top + k, top + k + 1};
      for (int j = 0; j < 3; j++) face[3 * nf + j] = tri_bottom[j];
      nf++;
      for (int j = 0; j < 3; j++) face[3 * nf + j] = tri_top[j];
      nf++;
    }
  }
}

// Writes the convex hull of mesh geom `geom` (MuJoCo's collision shape, from mesh_graph): the hull
// vertices in the order of the graph, and the hull triangles, which MuJoCo orients outward. Returns -1
// when it cannot allocate the id table it needs.
static int hydroMesh(const mjModel* m, int geom, mjtNum* vert, int* face) {
  const int mesh = m->geom_dataid[geom];
  const int* graph = m->mesh_graph + m->mesh_graphadr[mesh];
  const int nvert = graph[0], nface = graph[1];
  const int* vertex_id = graph + 2 + nvert;                       // hull vertex -> mesh vertex
  const int* face_id = graph + 2 + 3 * nvert + 3 * nface;         // face corner -> mesh vertex
  const float* source = m->mesh_vert + 3 * m->mesh_vertadr[mesh];

  int* hull_index = (int*)mju_malloc(sizeof(int) * (size_t)m->mesh_vertnum[mesh]);
  if (!hull_index) return -1;
  for (int i = 0; i < m->mesh_vertnum[mesh]; i++) hull_index[i] = -1;
  for (int i = 0; i < nvert; i++) {
    hull_index[vertex_id[i]] = i;
    for (int k = 0; k < 3; k++) vert[3 * i + k] = (mjtNum)source[3 * vertex_id[i] + k];
  }
  for (int i = 0; i < 3 * nface; i++) face[i] = hull_index[face_id[i]];
  mju_free(hull_index);
  return 0;
}

// Volume and centroid of a closed polyhedron: signed tetrahedra with the origin as apex.
static mjtNum hydroMoments(const mjtNum* vert, const int* face, int nface, mjtNum centroid[3]) {
  mjtNum volume = 0, moment[3] = {0, 0, 0};
  for (int f = 0; f < nface; f++) {
    const mjtNum* a = vert + 3 * face[3 * f + 0];
    const mjtNum* b = vert + 3 * face[3 * f + 1];
    const mjtNum* c = vert + 3 * face[3 * f + 2];
    mjtNum bc[3];
    mju_cross(bc, b, c);
    const mjtNum tetra = mju_dot3(a, bc) / 6;
    volume += tetra;
    for (int k = 0; k < 3; k++) moment[k] += tetra * (a[k] + b[k] + c[k]) / 4;
  }
  for (int k = 0; k < 3; k++) centroid[k] = volume > 0 ? moment[k] / volume : 0;
  return volume;
}

// Clips the polyhedron by a plane and keeps the part below it, in the plane's frame: z along the plane's
// normal, the apex A on the plane under the geom origin, `rot` (row-major) the geom's orientation in that
// frame and `lift` the height of the geom origin above the plane (so the origin is at (0, 0, lift)).
// Returns the volume of the part; `moment` receives its volume-weighted centroid relative to A, in the
// plane's frame: the centroid is A + moment / volume. For the plane z = surface the frame is the world's,
// rot = geom_xmat, lift = pos_z - surface and A = (pos_x, pos_y, surface).
//
// Each face is clipped as a polygon (Sutherland-Hodgman) and fanned into triangles; the signed
// tetrahedron of each triangle with the apex A is summed. A is on the plane, so the cap polygon of the
// clipped solid, which lies in the plane, adds nothing and is never built.
static mjtNum hydroClip(const HydroGeom* g, const mjtNum rot[9], mjtNum lift, mjtNum moment[3]) {
  mjtNum volume = 0;
  moment[0] = moment[1] = moment[2] = 0;

  for (int f = 0; f < g->nface; f++) {
    // the corners relative to A; the z coordinate is the height above the plane
    mjtNum corner[3][3];
    for (int j = 0; j < 3; j++) {
      mju_mulMatVec3(corner[j], rot, g->vert + 3 * g->face[3 * f + j]);
      corner[j][2] += lift;
    }

    mjtNum polygon[4][3];
    int n = 0;
    for (int j = 0; j < 3; j++) {
      const mjtNum* now = corner[j];
      const mjtNum* next = corner[(j + 1) % 3];
      const int now_below = now[2] <= 0, next_below = next[2] <= 0;
      if (now_below) {
        for (int k = 0; k < 3; k++) polygon[n][k] = now[k];
        n++;
      }
      if (now_below != next_below) {
        const mjtNum t = now[2] / (now[2] - next[2]);
        polygon[n][0] = now[0] + t * (next[0] - now[0]);
        polygon[n][1] = now[1] + t * (next[1] - now[1]);
        polygon[n][2] = 0;
        n++;
      }
    }

    for (int k = 1; k + 1 < n; k++) {
      mjtNum cross[3];
      mju_cross(cross, polygon[k], polygon[k + 1]);
      const mjtNum tetra = mju_dot3(polygon[0], cross) / 6;
      volume += tetra;
      for (int i = 0; i < 3; i++) moment[i] += tetra * (polygon[0][i] + polygon[k][i] + polygon[k + 1][i]) / 4;
    }
  }
  return volume;
}


//---------------------------------- submerged volume -----------------------------------------------

// The part of the ellipsoid geom g (x = pos + R S u, u in the unit ball) under a plane whose height
// above the geom origin is -height and whose unit normal n becomes w.u in u: w_i = S_i (R^T n)_i. The
// part under it is the cap {w.u / |w| <= h} of the unit ball, with h = -height / |w|. Returns its volume
// and writes its centroid in the world frame.
static mjtNum hydroEllipsoidCap(const HydroGeom* g, const mjtNum pos[3], const mjtNum rot[9], const mjtNum w[3],
                                mjtNum height, mjtNum centroid[3]) {
  const mjtNum norm = mju_norm3(w);
  const mjtNum h = -height / norm;
  if (h <= -1) return 0;
  if (h >= 1) {  // the ellipsoid is tilted so that all of it is under the plane although the bound is not
    for (int k = 0; k < 3; k++) centroid[k] = pos[k];
    return g->volume;
  }
  const mjtNum along = -3 * (1 - h) * (1 - h) / (4 * (2 - h));  // centroid of the cap along n
  const mjtNum u[3] = {along * w[0] / norm, along * w[1] / norm, along * w[2] / norm};
  const mjtNum su[3] = {g->axes[0] * u[0], g->axes[1] * u[1], g->axes[2] * u[2]};
  mju_mulMatVec3(centroid, rot, su);
  mju_addTo3(centroid, pos);
  return g->volume * (2 + 3 * h - h * h * h) / 4;
}

// The part of geom g under the plane z = surface, for the geom at pos with orientation rot. Returns its
// volume (0 when none of the geom is under the surface) and writes its centroid in the world frame.
static mjtNum hydroSubmerged(const HydroGeom* g, const mjtNum pos[3], const mjtNum rot[9], mjtNum surface,
                             mjtNum centroid[3]) {
  const mjtNum height = pos[2] - surface;  // of the geom origin above the surface
  if (height >= g->bound) return 0;

  if (height <= -g->bound) {  // wholly under: the geom's volume, at its centroid
    mju_mulMatVec3(centroid, rot, g->center);
    mju_addTo3(centroid, pos);
    return g->volume;
  }

  if (g->nface == 0) {
    // ellipsoid: n = e_z, so w_i = S_i R[2][i]
    const mjtNum w[3] = {g->axes[0] * rot[6], g->axes[1] * rot[7], g->axes[2] * rot[8]};
    return hydroEllipsoidCap(g, pos, rot, w, height, centroid);
  }

  mjtNum moment[3];
  const mjtNum clipped = hydroClip(g, rot, pos[2] - surface, moment);
  if (!(clipped > 0)) return 0;
  centroid[0] = pos[0] + moment[0] / clipped;
  centroid[1] = pos[1] + moment[1] / clipped;
  centroid[2] = surface + moment[2] / clipped;
  return g->volume * clipped / g->poly_volume;
}

// The part of geom g under the tangent plane of a wave surface at the geom origin: the plane through
// (pos_x, pos_y, elevation) with the normal (-slope_x, -slope_y, 1). Returns its volume and writes its
// centroid in the world frame, as hydroSubmerged, which is this function for a slope of 0 (that function
// is kept for calm water, whose forces must stay those of before the waves bit for bit).
static mjtNum hydroSubmergedTilted(const HydroGeom* g, const mjtNum pos[3], const mjtNum rot[9],
                                   mjtNum elevation, const mjtNum slope[2], mjtNum centroid[3]) {
  // the unit normal n of the plane; the geom origin is above (pos_x, pos_y, elevation), so its height
  // above the plane is (pos_z - elevation) n_z
  const mjtNum scale = 1 / hydroSqrt(1 + slope[0] * slope[0] + slope[1] * slope[1]);
  const mjtNum n[3] = {-slope[0] * scale, -slope[1] * scale, scale};
  const mjtNum height = (pos[2] - elevation) * n[2];
  if (height >= g->bound) return 0;

  if (height <= -g->bound) {  // wholly under: the geom's volume, at its centroid
    mju_mulMatVec3(centroid, rot, g->center);
    mju_addTo3(centroid, pos);
    return g->volume;
  }

  if (g->nface == 0) {
    mjtNum local[3];  // n in the geom frame
    mju_mulMatTVec3(local, rot, n);
    const mjtNum w[3] = {g->axes[0] * local[0], g->axes[1] * local[1], g->axes[2] * local[2]};
    return hydroEllipsoidCap(g, pos, rot, w, height, centroid);
  }

  // polyhedron: clipped in the plane's frame, the rotation P that takes e_z to n (Rodrigues' formula for
  // the turn about e_z x n = (-n_y, n_x, 0): P = I + [v]x + [v]x^2 / (1 + n_z)); n_z > 0, so 1 + n_z > 1
  const mjtNum c = 1 + n[2];
  const mjtNum plane[9] = {
    1 - n[0] * n[0] / c, -n[0] * n[1] / c,    n[0],
    -n[0] * n[1] / c,    1 - n[1] * n[1] / c, n[1],
    -n[0],               -n[1],               n[2],
  };
  mjtNum turned[9];  // P^T R: the geom's orientation in the plane's frame
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      turned[3 * i + j] = plane[i] * rot[j] + plane[3 + i] * rot[3 + j] + plane[6 + i] * rot[6 + j];
    }
  }
  mjtNum moment[3];
  const mjtNum clipped = hydroClip(g, turned, height, moment);
  if (!(clipped > 0)) return 0;

  // centroid = A + P moment / volume, with A = pos - height n the foot of the geom origin on the plane
  const mjtNum offset[3] = {moment[0] / clipped, moment[1] / clipped, moment[2] / clipped};
  mju_mulMatVec3(centroid, plane, offset);
  for (int k = 0; k < 3; k++) centroid[k] += pos[k] - height * n[k];
  return g->volume * clipped / g->poly_volume;
}


//---------------------------------- the ellipsoid fluid model --------------------------------------

// Added-mass coefficient of an ellipsoid with semi-axes (dx, dy, dz) along dx, by the 15-point
// Gauss-Kronrod rule of MuJoCo (engine_setconst.c:399-440, addedMassKappa), which integrates
// dx*dy*dz / sqrt((dx^2 + l)^3 (dy^2 + l) (dz^2 + l)) over l in [0, inf) with l = x^3 / (1 - x)^2.
// The weights, the nodes l and the derivatives dl/dx are the constants of that function.
static mjtNum hydroAddedMassKappa(mjtNum dx, mjtNum dy, mjtNum dz) {
  static const mjtNum weight[15] = {
    0.01146766, 0.03154605, 0.05239501, 0.07032663, 0.08450236,
    0.09517529, 0.10221647, 0.10474107, 0.10221647, 0.09517529,
    0.08450236, 0.07032663, 0.05239501, 0.03154605, 0.01146766
  };
  static const mjtNum node[15] = {
    7.865151709349917e-08, 1.7347976913907274e-05, 0.0003548008144506193,
    0.002846636252924549, 0.014094260903596077, 0.053063261727396636,
    0.17041978741317773, 0.5, 1.4036301548686991,
    3.9353484827022642, 11.644841677041734, 39.53187807410903,
    177.5711362220801, 1429.4772912937397, 54087.416549217705
  };
  static const mjtNum slope[15] = {
    5.538677720489877e-05, 0.002080868285293228, 0.016514126520723166,
    0.07261900344370877, 0.23985243401862602, 0.6868318249020725,
    1.8551129519182894, 5.0, 14.060031152313941,
    43.28941239611009, 156.58546376397112, 747.9826085305024,
    5827.4042950027115, 116754.0197944512, 25482945.327264845
  };

  const mjtNum invdx2 = 1 / (dx * dx), invdy2 = 1 / (dy * dy), invdz2 = 1 / (dz * dz);

  // l is non-dimensionalized by (dx^3 dy dz)^0.4, which is the square of the fifth root of dx^3 dy dz
  const mjtNum root = hydroFifthRoot(dx * dx * dx * dy * dz, (dx + dy + dz) / 3);
  const mjtNum scale = root * root;
  mjtNum kappa = 0;
  for (int i = 0; i < 15; i++) {
    const mjtNum lambda = scale * node[i];
    const mjtNum denom = (1 + lambda * invdx2) *
                         hydroSqrt((1 + lambda * invdx2) * (1 + lambda * invdy2) * (1 + lambda * invdz2));
    kappa += scale * slope[i] / denom * weight[i];
  }
  return kappa * invdx2;
}

// The virtual mass and virtual inertia (per unit fluid density) that setFluid (engine_setconst.c:443-490)
// stores in geom_fluid[6..11] for a geom with fluidshape="ellipsoid", for the ellipsoid `axes`.
static void hydroAddedMass(const mjtNum axes[3], mjtNum vmass[3], mjtNum vinertia[3]) {
  const mjtNum dx = axes[0], dy = axes[1], dz = axes[2];
  const mjtNum volume = 4.0 / 3.0 * mjPI * dx * dy * dz;

  // kappa is invariant to permutation of its last two arguments
  const mjtNum kx = hydroAddedMassKappa(dx, dy, dz);
  const mjtNum ky = hydroAddedMassKappa(dy, dz, dx);
  const mjtNum kz = hydroAddedMassKappa(dz, dx, dy);

  const mjtNum yz = dy * dy - dz * dz, zx = dz * dz - dx * dx, xy = dx * dx - dy * dy;
  const mjtNum xfac = yz * yz * hydroAbs(kz - ky) /
                      hydroMax(kBoundEps, hydroAbs(2 * yz + (dy * dy + dz * dz) * (ky - kz)));
  const mjtNum yfac = zx * zx * hydroAbs(kx - kz) /
                      hydroMax(kBoundEps, hydroAbs(2 * zx + (dz * dz + dx * dx) * (kz - kx)));
  const mjtNum zfac = xy * xy * hydroAbs(ky - kx) /
                      hydroMax(kBoundEps, hydroAbs(2 * xy + (dx * dx + dy * dy) * (kx - ky)));

  vmass[0] = volume * kx / hydroMax(kBoundEps, 2 - kx);
  vmass[1] = volume * ky / hydroMax(kBoundEps, 2 - ky);
  vmass[2] = volume * kz / hydroMax(kBoundEps, 2 - kz);
  vinertia[0] = volume * xfac / 5;
  vinertia[1] = volume * yfac / 5;
  vinertia[2] = volume * zfac / 5;
}

// Forces and torques from the fluid mass that moves with the geom (mj_addedMassForces without the
// acceleration terms). lvel = [angular; linear] in the geom frame; lfrc = [torque; force] is added to.
static void hydroAddedMassForces(const mjtNum lvel[6], mjtNum density, const mjtNum vmass[3],
                                 const mjtNum vinertia[3], mjtNum lfrc[6]) {
  const mjtNum* ang_vel = lvel;
  const mjtNum* lin_vel = lvel + 3;
  const mjtNum lin_mom[3] = {
    density * vmass[0] * lin_vel[0], density * vmass[1] * lin_vel[1], density * vmass[2] * lin_vel[2]
  };
  const mjtNum ang_mom[3] = {
    density * vinertia[0] * ang_vel[0], density * vinertia[1] * ang_vel[1], density * vinertia[2] * ang_vel[2]
  };

  mjtNum force[3], torque1[3], torque2[3];
  mju_cross(force, lin_mom, ang_vel);
  mju_cross(torque1, lin_mom, lin_vel);
  mju_cross(torque2, ang_mom, ang_vel);
  for (int k = 0; k < 3; k++) {
    lfrc[k] += torque1[k] + torque2[k];
    lfrc[3 + k] += force[k];
  }
}

// 8/15 pi d0 max(d1, d2)^4 for the semi-axis `dir` (mji_ellipsoid_max_moment, engine_passive.c)
static mjtNum hydroMaxMoment(const mjtNum size[3], int dir) {
  const mjtNum d0 = size[dir];
  const mjtNum d12 = hydroMax(size[(dir + 1) % 3], size[(dir + 2) % 3]);
  return 8.0 / 15.0 * mjPI * d0 * (d12 * d12) * (d12 * d12);
}

// Lift and drag on the ellipsoid with semi-axes `size` moving with lvel through water of the given
// density (mj_viscousForces, engine_passive.c, with fluid_viscosity = 0): Magnus and Kutta lift, blunt
// and slender drag, and angular drag. coef = blunt, slender, angular, Kutta, Magnus.
void hydroViscousForces(const mjtNum lvel[6], mjtNum density, const mjtNum size[3], const mjtNum coef[5],
                        mjtNum lfrc[6]) {
  const mjtNum blunt = coef[0], slender = coef[1], angular = coef[2], kutta = coef[3], magnus = coef[4];
  const mjtNum* ang_vel = lvel;
  const mjtNum* lin_vel = lvel + 3;
  const mjtNum volume = 4.0 / 3.0 * mjPI * size[0] * size[1] * size[2];
  const mjtNum d_max = hydroMax(hydroMax(size[0], size[1]), size[2]);
  const mjtNum d_min = hydroMin(hydroMin(size[0], size[1]), size[2]);
  const mjtNum d_mid = size[0] + size[1] + size[2] - d_max - d_min;
  const mjtNum A_max = mjPI * d_max * d_mid;

  mjtNum magnus_force[3];
  mju_cross(magnus_force, ang_vel, lin_vel);
  for (int k = 0; k < 3; k++) magnus_force[k] *= magnus * density * volume;

  // unit velocity and normalized semi-axes
  const mjtNum speed = mju_norm3(lin_vel);
  const mjtNum inv_speed = speed > mjMINVAL ? 1.0 / speed : 0.0;
  const mjtNum v[3] = {lin_vel[0] * inv_speed, lin_vel[1] * inv_speed, lin_vel[2] * inv_speed};
  const mjtNum inv_dmax = d_max > mjMINVAL ? 1.0 / d_max : 0.0;
  const mjtNum s[3] = {size[0] * inv_dmax, size[1] * inv_dmax, size[2] * inv_dmax};

  // the dot product between velocity and the normal to the cross-section that defines the body's
  // projection along velocity is proj_num / sqrt(proj_denom)
  const mjtNum a_raw = (s[1] * s[2]) * (s[1] * s[2]);
  const mjtNum b_raw = (s[2] * s[0]) * (s[2] * s[0]);
  const mjtNum c_raw = (s[0] * s[1]) * (s[0] * s[1]);
  const mjtNum proj_num = a_raw * v[0] * v[0] + b_raw * v[1] * v[1] + c_raw * v[2] * v[2];
  const mjtNum inv_proj_num = proj_num > mjMINVAL ? 1.0 / proj_num : 0.0;
  const mjtNum a = a_raw * inv_proj_num, b = b_raw * inv_proj_num, c = c_raw * inv_proj_num;
  const mjtNum proj_denom = a * a * v[0] * v[0] + b * b * v[1] * v[1] + c * c * v[2] * v[2];

  // projected surface in the direction of the velocity
  const mjtNum A_proj = mjPI * d_max * d_max * hydroSqrt(proj_num * proj_denom);

  // not-unit normal to the ellipsoid's projected area in the direction of velocity
  const mjtNum norm[3] = {a * v[0], b * v[1], c * v[2]};

  // cosine between velocity and normal to the surface, divided by proj_denom instead of its root to
  // account for the skipped normalization in norm
  const mjtNum cos_alpha = proj_denom > mjMINVAL ? 1.0 / proj_denom : 0.0;
  mjtNum kutta_circ[3], kutta_force[3];
  mju_cross(kutta_circ, norm, lin_vel);
  for (int k = 0; k < 3; k++) kutta_circ[k] *= kutta * density * cos_alpha * A_proj;
  mju_cross(kutta_force, kutta_circ, lin_vel);

  // moments of inertia that give the angular quadratic drag
  const mjtNum I_max = 8.0 / 15.0 * mjPI * d_mid * (d_max * d_max) * (d_max * d_max);
  mjtNum mom_visc[3];
  for (int k = 0; k < 3; k++) {
    const mjtNum II = hydroMaxMoment(size, k);
    mom_visc[k] = ang_vel[k] * (angular * II + slender * (I_max - II));
  }

  const mjtNum drag_lin = density * speed * (A_proj * blunt + slender * (A_max - A_proj));
  const mjtNum drag_ang = density * mju_norm3(mom_visc);

  for (int k = 0; k < 3; k++) {
    lfrc[k] -= drag_ang * ang_vel[k];
    lfrc[3 + k] += magnus_force[k] + kutta_force[k] - drag_lin * lin_vel[k];
  }
}

// The derivatives of the forces above with respect to lvel, in the layout of mjd_ellipsoidFluid
// (engine_derivative.c): B is row-major 6 x 6, rows [torque; force] like lfrc, columns [angular;
// linear] like lvel. Written for this plugin from the formulas of hydroAddedMassForces and
// hydroViscousForces, with the same intermediate values; w is the angular and u the linear velocity,
// [x]x the cross-product matrix, I the identity.

// Sets B to the derivative of hydroAddedMassForces. With p = rho vmass u and L = rho vinertia w
// (elementwise) and d(a x b) = da x b + a x db, da x b = -[b]x da:
//   force  p x w           d/dw = [p]x                            d/du = -[w]x diag(rho vmass)
//   torque p x u + L x w   d/dw = [L]x - [w]x diag(rho vinertia)   d/du = [p]x - [u]x diag(rho vmass)
static void hydroAddedMassDerivative(const mjtNum lvel[6], mjtNum density, const mjtNum vmass[3],
                                     const mjtNum vinertia[3], mjtNum B[36]) {
  const mjtNum* ang_vel = lvel;
  const mjtNum* lin_vel = lvel + 3;
  const mjtNum lin_mom[3] = {
    density * vmass[0] * lin_vel[0], density * vmass[1] * lin_vel[1], density * vmass[2] * lin_vel[2]
  };
  const mjtNum ang_mom[3] = {
    density * vinertia[0] * ang_vel[0], density * vinertia[1] * ang_vel[1], density * vinertia[2] * ang_vel[2]
  };
  mjtNum cross_w[9], cross_u[9], cross_p[9], cross_l[9];
  hydroCrossMatrix(cross_w, ang_vel);
  hydroCrossMatrix(cross_u, lin_vel);
  hydroCrossMatrix(cross_p, lin_mom);
  hydroCrossMatrix(cross_l, ang_mom);

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      B[6*i + j] = cross_l[3*i + j] - cross_w[3*i + j] * density * vinertia[j];
      B[6*i + 3 + j] = cross_p[3*i + j] - cross_u[3*i + j] * density * vmass[j];
      B[6*(3 + i) + j] = cross_p[3*i + j];
      B[6*(3 + i) + 3 + j] = -cross_w[3*i + j] * density * vmass[j];
    }
  }
}

// Adds the derivative of hydroViscousForces to B.
//   Magnus lift   c_m w x u, c_m = magnus rho V        d/dw = -c_m [u]x        d/du = c_m [w]x
//   angular drag  -rho |q| w, q = c w (elementwise) with c_k = angular II_k + slender (I_max - II_k)
//                                                       d/dw = -rho (|q| I + w (c q)^T / |q|)
//   With v = u / |u| the unit velocity, n = norm (= (a, b, c) v elementwise; n . v = 1), C = cos_alpha
//   and m = (a, b, c) n elementwise: A_proj, n and C depend on v only, and
//     |u| dA_proj/du = A_proj (C m - n)^T                    (A_proj = pi d_max^2 sqrt(proj_num proj_denom))
//     |u| dn/du = diag(a, b, c) + n v^T - 2 n n^T,  |u| d(C A_proj)/du = C A_proj (3 n - C m - 2 v)^T
//   blunt and slender drag  -rho |u| k u, k = A_proj blunt + slender (A_max - A_proj)
//     d/du = -rho |u| (k (I + v v^T) + (blunt - slender) A_proj v (C m - n)^T)
//   Kutta lift  (n x u) x u scaled by kappa = kutta rho C A_proj, = kappa (u (n . u) - n |u|^2)
//     d/du = kappa |u| (I + 2 v n^T - 2 n v^T - diag(a, b, c) + (v - n) (n - C m - v)^T)
//   At |u| <= mjMINVAL hydroViscousForces sets v = 0 and its linear terms vanish with u, so they add
//   nothing.
void hydroViscousDerivative(const mjtNum lvel[6], mjtNum density, const mjtNum size[3], const mjtNum coef[5],
                            mjtNum B[36]) {
  const mjtNum blunt = coef[0], slender = coef[1], angular = coef[2], kutta = coef[3], magnus = coef[4];
  const mjtNum* ang_vel = lvel;
  const mjtNum* lin_vel = lvel + 3;
  const mjtNum volume = 4.0 / 3.0 * mjPI * size[0] * size[1] * size[2];
  const mjtNum d_max = hydroMax(hydroMax(size[0], size[1]), size[2]);
  const mjtNum d_min = hydroMin(hydroMin(size[0], size[1]), size[2]);
  const mjtNum d_mid = size[0] + size[1] + size[2] - d_max - d_min;
  const mjtNum A_max = mjPI * d_max * d_mid;

  // Magnus lift
  const mjtNum magnus_coef = magnus * density * volume;
  mjtNum cross_w[9], cross_u[9];
  hydroCrossMatrix(cross_w, ang_vel);
  hydroCrossMatrix(cross_u, lin_vel);
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      B[6*(3 + i) + j] -= magnus_coef * cross_u[3*i + j];
      B[6*(3 + i) + 3 + j] += magnus_coef * cross_w[3*i + j];
    }
  }

  // angular drag
  const mjtNum I_max = 8.0 / 15.0 * mjPI * d_mid * (d_max * d_max) * (d_max * d_max);
  mjtNum mom_coef[3], mom_visc[3];
  for (int k = 0; k < 3; k++) {
    const mjtNum II = hydroMaxMoment(size, k);
    mom_coef[k] = angular * II + slender * (I_max - II);
    mom_visc[k] = ang_vel[k] * mom_coef[k];
  }
  const mjtNum mom = mju_norm3(mom_visc);
  const mjtNum inv_mom = mom > mjMINVAL ? 1.0 / mom : 0.0;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      B[6*i + j] -= density * ang_vel[i] * mom_coef[j] * mom_visc[j] * inv_mom;
    }
    B[7*i] -= density * mom;
  }

  // the linear terms, with the intermediate values of hydroViscousForces
  const mjtNum speed = mju_norm3(lin_vel);
  if (!(speed > mjMINVAL)) return;
  const mjtNum inv_speed = 1.0 / speed;
  const mjtNum v[3] = {lin_vel[0] * inv_speed, lin_vel[1] * inv_speed, lin_vel[2] * inv_speed};
  const mjtNum inv_dmax = d_max > mjMINVAL ? 1.0 / d_max : 0.0;
  const mjtNum s[3] = {size[0] * inv_dmax, size[1] * inv_dmax, size[2] * inv_dmax};
  const mjtNum a_raw = (s[1] * s[2]) * (s[1] * s[2]);
  const mjtNum b_raw = (s[2] * s[0]) * (s[2] * s[0]);
  const mjtNum c_raw = (s[0] * s[1]) * (s[0] * s[1]);
  const mjtNum proj_num = a_raw * v[0] * v[0] + b_raw * v[1] * v[1] + c_raw * v[2] * v[2];
  const mjtNum inv_proj_num = proj_num > mjMINVAL ? 1.0 / proj_num : 0.0;
  const mjtNum axis[3] = {a_raw * inv_proj_num, b_raw * inv_proj_num, c_raw * inv_proj_num};
  const mjtNum proj_denom = axis[0] * axis[0] * v[0] * v[0] + axis[1] * axis[1] * v[1] * v[1] +
                            axis[2] * axis[2] * v[2] * v[2];
  const mjtNum A_proj = mjPI * d_max * d_max * hydroSqrt(proj_num * proj_denom);
  const mjtNum norm[3] = {axis[0] * v[0], axis[1] * v[1], axis[2] * v[2]};
  const mjtNum cos_alpha = proj_denom > mjMINVAL ? 1.0 / proj_denom : 0.0;

  // e = C m - n, so |u| dA_proj/du = A_proj e^T, and the Kutta term's last factor n - C m - v = -e - v
  mjtNum e[3];
  for (int k = 0; k < 3; k++) e[k] = cos_alpha * axis[k] * norm[k] - norm[k];

  const mjtNum drag_coef = A_proj * blunt + slender * (A_max - A_proj);
  const mjtNum kappa = kutta * density * cos_alpha * A_proj;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      const mjtNum identity = i == j ? 1 : 0;
      const mjtNum drag = drag_coef * (identity + v[i] * v[j]) + (blunt - slender) * A_proj * v[i] * e[j];
      const mjtNum lift = identity * (1 - axis[i]) + 2 * v[i] * norm[j] - 2 * norm[i] * v[j] -
                          (v[i] - norm[i]) * (e[j] + v[j]);
      B[6*(3 + i) + 3 + j] += speed * (kappa * lift - density * drag);
    }
  }
}


//---------------------------------- building the cache ---------------------------------------------

// mju_geomSemiAxes (engine_util_misc.c:444): the semi-axes of the ellipsoid that stands in for a geom.
static void hydroSemiAxes(mjtNum axes[3], const mjtNum size[3], int type) {
  switch (type) {
  case mjGEOM_SPHERE:
    axes[0] = axes[1] = axes[2] = size[0];
    break;
  case mjGEOM_CAPSULE:
    axes[0] = axes[1] = size[0];
    axes[2] = size[1] + size[0];
    break;
  case mjGEOM_CYLINDER:
    axes[0] = axes[1] = size[0];
    axes[2] = size[1];
    break;
  default:
    axes[0] = size[0];
    axes[1] = size[1];
    axes[2] = size[2];
  }
}

// A body is acted on by the world instance when it moves with a degree of freedom (not welded to the
// world), is not a mocap body, and has no instance of this plugin of its own.
static int hydroBodySelected(const mjModel* m, int plugin_slot, int body) {
  if (m->body_weldid[body] == 0 || m->body_mocapid[body] >= 0) return 0;
  const int own = m->body_plugin[body];
  return !(own >= 0 && m->plugin[own] == plugin_slot);
}

static int hydroGeomSelected(const mjModel* m, int geom) {
  return m->geom_contype[geom] != 0 || m->geom_conaffinity[geom] != 0;
}

static const char* hydroGeomName(const mjModel* m, int geom) {
  const char* name = mj_id2name(m, mjOBJ_GEOM, geom);
  return (name && name[0]) ? name : "(unnamed)";
}

// Number of vertices and triangles of the polyhedron of a geom; 0 and 0 for a sphere or ellipsoid.
// Returns -1 (after a warning) for a geom that has no volume model.
static int hydroPolyhedronSize(const mjModel* m, const char* instance_name, int geom, int* nvert, int* nface) {
  *nvert = 0;
  *nface = 0;
  switch (m->geom_type[geom]) {
  case mjGEOM_SPHERE:
  case mjGEOM_ELLIPSOID:
    return 0;
  case mjGEOM_BOX:
    *nvert = 8;
    *nface = 12;
    return 0;
  case mjGEOM_CYLINDER:
  case mjGEOM_CAPSULE: {
    HydroProfile profile;
    hydroProfile(m->geom_type[geom], m->geom_size + 3 * geom, &profile);
    hydroRevolveCounts(&profile, nvert, nface);
    return 0;
  }
  case mjGEOM_MESH: {
    const int adr = m->mesh_graphadr[m->geom_dataid[geom]];
    if (adr < 0) {
      mju_warning("robosim.hydrodynamics instance '%s': colliding mesh geom %d ('%s') has no convex hull",
                  instance_name, geom, hydroGeomName(m, geom));
      return -1;
    }
    *nvert = m->mesh_graph[adr];
    *nface = m->mesh_graph[adr + 1];
    return 0;
  }
  default:
    mju_warning("robosim.hydrodynamics instance '%s': colliding geom %d ('%s') of a moving body has a type "
                "without a volume model (plane, height field or SDF); use a primitive or a mesh",
                instance_name, geom, hydroGeomName(m, geom));
    return -1;
  }
}

// Fills the cache of one geom; vert and face are the room for its polyhedron. Returns 0 on success, -1
// after a warning.
static int hydroFillGeom(const mjModel* m, const char* instance_name, int geom, HydroGeom* g, mjtNum* vert,
                         int* face) {
  const int type = m->geom_type[geom];
  const mjtNum* size = m->geom_size + 3 * geom;
  g->geom = geom;
  g->body = m->geom_bodyid[geom];
  hydroSemiAxes(g->axes, size, type);
  mju_zero3(g->center);

  // polyhedron and volume; the first pass has already accepted the geom's type
  (void)hydroPolyhedronSize(m, instance_name, geom, &g->nvert, &g->nface);
  g->vert = vert;
  g->face = face;
  g->poly_volume = 0;
  if (type == mjGEOM_SPHERE || type == mjGEOM_ELLIPSOID) {
    g->volume = 4.0 / 3.0 * mjPI * g->axes[0] * g->axes[1] * g->axes[2];
    g->bound = hydroMax(hydroMax(g->axes[0], g->axes[1]), g->axes[2]);
  } else {
    if (type == mjGEOM_BOX) {
      hydroBox(size, vert, face);
    } else if (type == mjGEOM_MESH) {
      if (hydroMesh(m, geom, vert, face) != 0) {
        mju_warning("robosim.hydrodynamics instance '%s': could not allocate memory", instance_name);
        return -1;
      }
    } else {
      HydroProfile profile;
      hydroProfile(type, size, &profile);
      hydroRevolve(&profile, vert, face);
    }

    g->poly_volume = hydroMoments(vert, face, g->nface, g->center);
    if (!(g->poly_volume > 0)) {
      mju_warning("robosim.hydrodynamics instance '%s': colliding geom %d ('%s') has no positive volume "
                  "(a degenerate shape or a convex hull with inward faces)",
                  instance_name, geom, hydroGeomName(m, geom));
      return -1;
    }

    // the volume of the shape, which the polyhedron approximates only for a cylinder and a capsule
    const mjtNum disc = mjPI * size[0] * size[0];
    if (type == mjGEOM_CYLINDER) g->volume = disc * 2 * size[1];
    else if (type == mjGEOM_CAPSULE) g->volume = disc * 2 * size[1] + 4.0 / 3.0 * mjPI * size[0] * size[0] * size[0];
    else g->volume = g->poly_volume;

    g->bound = 0;
    for (int i = 0; i < g->nvert; i++) g->bound = hydroMax(g->bound, mju_norm3(vert + 3 * i));
  }

  // fluid coefficients: the geom's own, or MuJoCo's defaults with the added mass setFluid would compute
  const mjtNum* fluid = m->geom_fluid + mjNFLUID * geom;
  if (fluid[0] > 0) {
    g->scale = fluid[0];
    for (int i = 0; i < 5; i++) g->coef[i] = fluid[1 + i];
    for (int i = 0; i < 3; i++) {
      g->vmass[i] = fluid[6 + i];
      g->vinertia[i] = fluid[9 + i];
    }
  } else {
    g->scale = 1;
    for (int i = 0; i < 5; i++) g->coef[i] = kDefaultCoef[i];
    hydroAddedMass(g->axes, g->vmass, g->vinertia);
  }
  return 0;
}

HydroWorld* hydroWorldCreate(const mjModel* m, int instance, const char* instance_name, mjtNum density,
                             mjtNum surface, const mjtNum current[3], const HydroWaves* waves,
                             const HydroSurfaces* surfaces) {
  const int plugin_slot = m->plugin[instance];

  // first pass: how many geoms, vertices and faces
  int ngeom = 0, nvert = 0, nface = 0;
  for (int b = 1; b < m->nbody; b++) {
    if (!hydroBodySelected(m, plugin_slot, b)) continue;
    for (int j = 0; j < m->body_geomnum[b]; j++) {
      const int geom = m->body_geomadr[b] + j;
      if (!hydroGeomSelected(m, geom)) continue;
      int v, f;
      if (hydroPolyhedronSize(m, instance_name, geom, &v, &f) != 0) return NULL;
      ngeom++;
      nvert += v;
      nface += f;
    }
  }

  // the rope elements (fork change 17)
  const int nflex = hydroFlexCount(m, instance_name);

  const size_t bytes = sizeof(HydroWorld) + sizeof(HydroGeom) * (size_t)ngeom +
                       sizeof(HydroFlexElem) * (size_t)nflex +
                       sizeof(mjtNum) * 3 * (size_t)nvert + sizeof(int) * 3 * (size_t)nface;
  HydroWorld* world = (HydroWorld*)mju_malloc(bytes);
  if (!world) {
    mju_warning("robosim.hydrodynamics instance '%s': could not allocate memory", instance_name);
    return NULL;
  }
  world->density = density;
  world->surface = surface;
  for (int k = 0; k < 3; k++) world->current[k] = current[k];
  world->waves = waves;
  world->surfaces = surfaces;
  world->ngeom = ngeom;
  world->geom = (HydroGeom*)(world + 1);
  world->nflex = nflex;
  world->flex = (HydroFlexElem*)(world->geom + ngeom);
  hydroFlexFill(m, world->flex);
  mjtNum* vert = (mjtNum*)(world->flex + nflex);
  int* face = (int*)(vert + 3 * nvert);

  // second pass: the cache of each geom, ordered by body
  int n = 0;
  for (int b = 1; b < m->nbody; b++) {
    if (!hydroBodySelected(m, plugin_slot, b)) continue;
    for (int j = 0; j < m->body_geomnum[b]; j++) {
      const int geom = m->body_geomadr[b] + j;
      if (!hydroGeomSelected(m, geom)) continue;
      if (hydroFillGeom(m, instance_name, geom, world->geom + n, vert, face) != 0) {
        mju_free(world);
        return NULL;
      }
      vert += 3 * world->geom[n].nvert;
      face += 3 * world->geom[n].nface;
      n++;
    }
  }
  return world;
}

void hydroWorldDestroy(HydroWorld* world) {
  mju_free(world);
}


//---------------------------------- the forces -----------------------------------------------------

// The submerged volume of one geom. When it is positive, also the centroid of the submerged part, whether
// a wave zone moves the water there (`moving`, then with the orbital acceleration), and lvel, the geom's
// velocity relative to the water ([angular; linear] in the geom frame): the current, plus the orbital
// velocity in a wave. hydroGeomForces and hydroGeomDerivative both read the water through it.
static mjtNum hydroGeomWater(const mjModel* m, const mjData* d, const HydroWorld* world, const HydroGeom* g,
                             mjtNum centroid[3], int* moving, mjtNum orbital_accel[3], mjtNum lvel[6]) {
  const mjtNum* pos = d->geom_xpos + 3 * g->geom;
  const mjtNum* rot = d->geom_xmat + 9 * g->geom;

  // the mean surface: the one of the body of water that holds the centre of the geom's volume (fork change
  // 19), or the world's. A geom whose centre is on dry ground or off the grid has no water.
  mjtNum mean = world->surface;
  if (world->surfaces) {
    mjtNum middle[3];
    mju_mulMatVec3(middle, rot, g->center);
    if (!hydroSurfaceAt(world->surfaces, pos[0] + middle[0], pos[1] + middle[1], &mean)) return 0;
  }

  // the surface: the tangent plane of the waves at the geom origin, or the calm plane z = mean
  mjtNum elevation, slope[2];
  const int wavy = world->waves && hydroWaveAt(world->waves, mean, d->time, pos, &elevation, slope, NULL, NULL);
  const mjtNum submerged = wavy ? hydroSubmergedTilted(g, pos, rot, elevation, slope, centroid)
                                : hydroSubmerged(g, pos, rot, mean, centroid);
  if (!(submerged > 0)) return submerged;

  // the orbital velocity and acceleration of the water at the centroid, where a wave zone reaches it
  mjtNum orbital[3];
  *moving = world->waves && hydroWaveAt(world->waves, mean, d->time, centroid, NULL, NULL, orbital, orbital_accel);

  // the velocity relative to the water
  mjtNum lwater[3];
  mj_objectVelocity(m, d, mjOBJ_GEOM, g->geom, lvel, /*flg_local=*/1);
  if (*moving) {
    const mjtNum water[3] = {world->current[0] + orbital[0], world->current[1] + orbital[1],
                             world->current[2] + orbital[2]};
    mju_mulMatTVec3(lwater, rot, water);
  } else {
    mju_mulMatTVec3(lwater, rot, world->current);
  }
  for (int k = 0; k < 3; k++) lvel[3 + k] -= lwater[k];
  return submerged;
}

// Adds the force and torque of one geom to the sums of its body: `force` in the world frame, `torque`
// in the world frame about the body's centre of mass `com`. Returns 1 when the geom is under water.
static int hydroGeomForces(const mjModel* m, const mjData* d, const HydroWorld* world, const HydroGeom* g,
                           const mjtNum com[3], mjtNum force[3], mjtNum torque[3]) {
  const mjtNum* pos = d->geom_xpos + 3 * g->geom;
  const mjtNum* rot = d->geom_xmat + 9 * g->geom;
  mjtNum centroid[3], orbital_accel[3], lvel[6];
  int moving = 0;
  const mjtNum submerged = hydroGeomWater(m, d, world, g, centroid, &moving, orbital_accel, lvel);
  if (!(submerged > 0)) return 0;

  // buoyancy, at the centroid of the submerged part; in a wave with the Froude-Krylov force
  // rho V_sub a_w = -lift a_w, at the same point
  const mjtNum lift = -world->density * submerged;
  mjtNum buoyancy[3] = {lift * m->opt.gravity[0], lift * m->opt.gravity[1], lift * m->opt.gravity[2]};
  if (moving) {
    for (int k = 0; k < 3; k++) buoyancy[k] -= lift * orbital_accel[k];
  }

  // drag and the added-mass terms, in the geom frame, on the velocity relative to the water
  mjtNum lfrc[6] = {0, 0, 0, 0, 0, 0};
  hydroAddedMassForces(lvel, world->density, g->vmass, g->vinertia, lfrc);
  hydroViscousForces(lvel, world->density, g->axes, g->coef, lfrc);
  const mjtNum fraction = g->scale * submerged / g->volume;
  for (int k = 0; k < 6; k++) lfrc[k] *= fraction;

  // to the world frame
  mjtNum drag_torque[3], drag_force[3];
  mju_mulMatVec3(drag_torque, rot, lfrc);
  mju_mulMatVec3(drag_force, rot, lfrc + 3);

  // the sum acts at the geom origin: the buoyancy adds the torque of its offset
  mjtNum total[3], lever[3], offset_torque[3], moment[3];
  for (int k = 0; k < 3; k++) {
    total[k] = buoyancy[k] + drag_force[k];
    lever[k] = centroid[k] - pos[k];
  }
  mju_cross(offset_torque, lever, buoyancy);
  for (int k = 0; k < 3; k++) offset_torque[k] += drag_torque[k];

  // and moves to the body's centre of mass
  for (int k = 0; k < 3; k++) lever[k] = pos[k] - com[k];
  mju_cross(moment, lever, total);
  for (int k = 0; k < 3; k++) {
    force[k] += total[k];
    torque[k] += offset_torque[k] + moment[k];
  }
  return 1;
}

// Adds to D the derivative of the drag, lift and added-mass forces of one geom (hydroGeomForces) with
// respect to the velocity of its body, with the submerged volume and the water's velocity held fixed.
// D is row-major 6 x 6, d[F; T_com] / d[v_com; omega] in the world frame with the torque about the
// body's centre of mass `com`, as mjd_addBodyVelDeriv takes it. Returns 1 when the geom is under water.
static int hydroGeomDerivative(const mjModel* m, const mjData* d, const HydroWorld* world, const HydroGeom* g,
                               const mjtNum com[3], mjtNum D[36]) {
  mjtNum centroid[3], orbital_accel[3], lvel[6];
  int moving = 0;
  const mjtNum submerged = hydroGeomWater(m, d, world, g, centroid, &moving, orbital_accel, lvel);
  if (!(submerged > 0)) return 0;

  // d lfrc / d lvel in the geom frame, scaled as hydroGeomForces scales lfrc
  mjtNum B[36];
  hydroAddedMassDerivative(lvel, world->density, g->vmass, g->vinertia, B);
  hydroViscousDerivative(lvel, world->density, g->axes, g->coef, B);
  const mjtNum fraction = g->scale * submerged / g->volume;

  // lvel = G [v_com; omega] with R the geom's rotation and r = pos - com: omega_l = R^T omega and
  // u_l = R^T (v_com + omega x r) = R^T v_com - R^T [r]x omega. The wrench at the centre of mass is
  // F = R f_l, T_com = R tau_l + r x R f_l, which is G^T lfrc, so D += G^T (fraction B) G.
  const mjtNum* pos = d->geom_xpos + 3 * g->geom;
  const mjtNum* rot = d->geom_xmat + 9 * g->geom;
  const mjtNum r[3] = {pos[0] - com[0], pos[1] - com[1], pos[2] - com[2]};
  mjtNum cross_r[9];
  hydroCrossMatrix(cross_r, r);
  mjtNum G[36];
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      mjtNum lever = 0;
      for (int k = 0; k < 3; k++) lever += rot[3*k + i] * cross_r[3*k + j];
      G[6*i + j] = 0;
      G[6*i + 3 + j] = rot[3*j + i];
      G[6*(3 + i) + j] = rot[3*j + i];
      G[6*(3 + i) + 3 + j] = -lever;
    }
  }
  mjtNum BG[36];
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 6; j++) {
      mjtNum sum = 0;
      for (int k = 0; k < 6; k++) sum += B[6*i + k] * G[6*k + j];
      BG[6*i + j] = sum;
    }
  }
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 6; j++) {
      mjtNum sum = 0;
      for (int k = 0; k < 6; k++) sum += G[6*k + i] * BG[6*k + j];
      D[6*i + j] += fraction * sum;
    }
  }
  return 1;
}

void hydroWorldCompute(const mjModel* m, mjData* d, const HydroWorld* world) {
  int body = -1;      // the body whose sums are being collected; the geoms are ordered by body
  int touched = 0;    // some geom of that body is under water
  mjtNum force[3] = {0, 0, 0}, torque[3] = {0, 0, 0};

  for (int i = 0; i <= world->ngeom; i++) {
    const int next = i < world->ngeom ? world->geom[i].body : -1;
    if (next != body) {
      if (touched) mj_applyFT(m, d, force, torque, d->xipos + 3 * body, body, d->qfrc_passive);
      body = next;
      touched = 0;
      force[0] = force[1] = force[2] = 0;
      torque[0] = torque[1] = torque[2] = 0;
    }
    if (i < world->ngeom) {
      touched |= hydroGeomForces(m, d, world, world->geom + i, d->xipos + 3 * body, force, torque);
    }
  }

  // the ropes (fork change 17)
  if (world->nflex) {
    const HydroWater water = {world->density, world->surface,
                              {world->current[0], world->current[1], world->current[2]}, world->waves,
                              world->surfaces};
    hydroFlexCompute(m, d, &water, world->nflex, world->flex);
  }
}

void hydroWorldDerivative(const mjModel* m, mjData* d, const HydroWorld* world) {
  int body = -1;      // the body whose derivative is being collected; the geoms are ordered by body
  int touched = 0;    // some geom of that body is under water
  mjtNum D[36];
  mju_zero(D, 36);

  for (int i = 0; i <= world->ngeom; i++) {
    const int next = i < world->ngeom ? world->geom[i].body : -1;
    if (next != body) {
      if (touched) mjd_addBodyVelDeriv(m, d, body, D);
      body = next;
      touched = 0;
      mju_zero(D, 36);
    }
    if (i < world->ngeom) {
      touched |= hydroGeomDerivative(m, d, world, world->geom + i, d->xipos + 3 * body, D);
    }
  }

  // the ropes (fork change 17)
  if (world->nflex) {
    const HydroWater water = {world->density, world->surface,
                              {world->current[0], world->current[1], world->current[2]}, world->waves,
                              world->surfaces};
    hydroFlexDerivative(m, d, &water, world->nflex, world->flex);
  }
}
