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
//   V_sub  the volume of the geom under the plane z = surface, and c its centroid (see "Submerged
//          volume" below).
//   1. Buoyancy.  F_b = -rho * V_sub * g, at c. It points against gravity.
//   2. Drag and the added-mass Coriolis terms, from MuJoCo's own ellipsoid fluid model
//      (engine_passive.c: mj_ellipsoidFluidModel, mj_addedMassForces, mj_viscousForces) with the
//      viscosity term set to 0: the geom is replaced by the ellipsoid with the semi-axes of
//      mju_geomSemiAxes (engine_util_misc.c), the velocity is the geom's velocity relative to the water
//      (the current is subtracted), and the density is the water's. The coefficients (blunt, slender,
//      angular drag, Kutta lift, Magnus lift) and the virtual mass and inertia are the geom's own
//      geom_fluid when it has any (fluidshape="ellipsoid"). A geom without them gets MuJoCo's default
//      coefficients and the virtual mass and inertia that MuJoCo's setFluid (engine_setconst.c) would
//      compute for it. The added-mass inertia (-A d(nu)/dt) is not applied, only the Coriolis terms,
//      like MuJoCo itself does. There is no Stokes term (no viscosity is configured).
//      All of it is scaled by the submerged fraction V_sub / V of the geom.
//   The forces of the geoms of a body are summed and applied to the body once, with mj_applyFT.
//
// Submerged volume
//   Sphere and ellipsoid: exact. The ellipsoid is the image of the unit ball under x = p + R S u, so the
//   plane z = surface becomes a plane in u, the submerged part is a spherical cap, and the cap's
//   volume and centroid are closed forms: with h the signed distance of the plane from the ball's
//   centre, volume fraction (2 + 3h - h^3) / 4 and centroid -3 (1 - h)^2 / (4 (2 - h)) along the normal.
//   Box and mesh: exact for the polyhedron. A box is a polyhedron; a mesh is its convex hull (the hull
//   MuJoCo collides with, from mesh_graph). The polyhedron is clipped by the plane and the volume and
//   centroid are the sums of signed tetrahedra whose apex is on the plane: the cap that closes the
//   clipped solid lies in the plane, so its tetrahedra have no volume and it need not be built.
//   Cylinder and capsule: a fixed polyhedron approximates the shape (kSides sides, kRings rings per
//   hemisphere), clipped the same way. The polyhedron is inscribed, so it is a little smaller than the
//   shape; the submerged volume is the shape's volume times the clipped part of the polyhedron
//   (V_sub = V * clipped / polyhedron volume), so a fully submerged geom has exactly its volume, and
//   the approximation only shapes the transition.
//   A geom that is wholly under or wholly above the surface is found with its bounding sphere and costs
//   no clipping.
//
// Memory and threads. hydroWorldCreate allocates the cache of every geom once (the polyhedra too).
// hydroWorldCompute allocates nothing, reads only the cache and the model, and writes only the mjData
// it is given.

#include <stddef.h>
#include <stdint.h>

#include <mujoco/mujoco.h>
#include "hydro_world.h"

_Static_assert(sizeof(mjtNum) == sizeof(uint64_t), "hydroSqrt reads the bits of an mjtNum as a 64-bit integer");

// Resolution of the polyhedra that approximate a cylinder and a capsule: the sides of a ring, and the
// rings per hemisphere of a capsule (the equator ring not counted). These are numerical resolutions,
// not physical values; the error they leave is measured in README.md.
enum { kSides = 24, kRings = 6, kMaxPoints = 2 * kRings + 2 };

// MuJoCo's default fluidcoef (the geom attribute): blunt drag, slender drag, angular drag, Kutta lift,
// Magnus lift. user_init.c:151-155 (mjs_defaultGeom), documented in XMLreference.rst (geom, fluidcoef).
static const mjtNum kDefaultCoef[5] = {0.5, 0.25, 1.5, 1.0, 1.0};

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
  int ngeom;
  HydroGeom* geom;        // ordered by body, in the same block as the world
};


//---------------------------------- small math -----------------------------------------------------

// No C library: the library is built freestanding, and MuJoCo's mju_sqrt, mju_sin and mju_pow are
// macros for the C library, not exported functions.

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

// Clips the polyhedron, placed at pos with orientation rot (row-major), by the plane z = surface and
// keeps the part below it. Returns its volume; `moment` receives the volume-weighted centroid relative
// to the apex A = (pos_x, pos_y, surface): the centroid is A + moment / volume.
//
// Each face is clipped as a polygon (Sutherland-Hodgman) and fanned into triangles; the signed
// tetrahedron of each triangle with the apex A is summed. A is on the plane, so the cap polygon of the
// clipped solid, which lies in the plane, adds nothing and is never built.
static mjtNum hydroClip(const HydroGeom* g, const mjtNum pos[3], const mjtNum rot[9], mjtNum surface,
                        mjtNum moment[3]) {
  mjtNum volume = 0;
  moment[0] = moment[1] = moment[2] = 0;
  const mjtNum lift = pos[2] - surface;  // height of the geom origin above the plane = of A below it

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
    // ellipsoid: x = pos + R S u, the plane is w.u = -height with w_i = S_i R[2][i]. The part under it
    // is the cap {n.u <= h} of the unit ball, with n = w/|w| and h = -height/|w|.
    const mjtNum w[3] = {g->axes[0] * rot[6], g->axes[1] * rot[7], g->axes[2] * rot[8]};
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

  mjtNum moment[3];
  const mjtNum clipped = hydroClip(g, pos, rot, surface, moment);
  if (!(clipped > 0)) return 0;
  centroid[0] = pos[0] + moment[0] / clipped;
  centroid[1] = pos[1] + moment[1] / clipped;
  centroid[2] = surface + moment[2] / clipped;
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
static void hydroViscousForces(const mjtNum lvel[6], mjtNum density, const mjtNum size[3],
                               const mjtNum coef[5], mjtNum lfrc[6]) {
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
                             mjtNum surface, const mjtNum current[3]) {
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

  const size_t bytes = sizeof(HydroWorld) + sizeof(HydroGeom) * (size_t)ngeom +
                       sizeof(mjtNum) * 3 * (size_t)nvert + sizeof(int) * 3 * (size_t)nface;
  HydroWorld* world = (HydroWorld*)mju_malloc(bytes);
  if (!world) {
    mju_warning("robosim.hydrodynamics instance '%s': could not allocate memory", instance_name);
    return NULL;
  }
  world->density = density;
  world->surface = surface;
  for (int k = 0; k < 3; k++) world->current[k] = current[k];
  world->ngeom = ngeom;
  world->geom = (HydroGeom*)(world + 1);
  mjtNum* vert = (mjtNum*)(world->geom + ngeom);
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

// Adds the force and torque of one geom to the sums of its body: `force` in the world frame, `torque`
// in the world frame about the body's centre of mass `com`. Returns 1 when the geom is under water.
static int hydroGeomForces(const mjModel* m, const mjData* d, const HydroWorld* world, const HydroGeom* g,
                           const mjtNum com[3], mjtNum force[3], mjtNum torque[3]) {
  const mjtNum* pos = d->geom_xpos + 3 * g->geom;
  const mjtNum* rot = d->geom_xmat + 9 * g->geom;

  mjtNum centroid[3];
  const mjtNum submerged = hydroSubmerged(g, pos, rot, world->surface, centroid);
  if (!(submerged > 0)) return 0;

  // buoyancy, at the centroid of the submerged part
  const mjtNum lift = -world->density * submerged;
  const mjtNum buoyancy[3] = {lift * m->opt.gravity[0], lift * m->opt.gravity[1], lift * m->opt.gravity[2]};

  // drag and the added-mass terms, in the geom frame, on the velocity relative to the water
  mjtNum lvel[6], lwater[3], lfrc[6] = {0, 0, 0, 0, 0, 0};
  mj_objectVelocity(m, d, mjOBJ_GEOM, g->geom, lvel, /*flg_local=*/1);
  mju_mulMatTVec3(lwater, rot, world->current);
  for (int k = 0; k < 3; k++) lvel[3 + k] -= lwater[k];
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
}
