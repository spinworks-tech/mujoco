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

// Water forces on ropes (fork change 17), in the world mode of "robosim.hydrodynamics": the flexes of dim 1
// (a flexcomp dim="1"), whose vertices are bodies of their own. The geoms of hydro_world.c never see them:
// a rope has no geom, so before this change the water did not act on a rope at all.
//
// The rope
//   A rope is a chain of vertices (point masses, each in a vertex body with its own translation dofs, or
//   pinned to a parent body) joined by edges. An edge has the flex radius r and the rest length L0
//   (m->flexedge_length0), so it is a cylinder of volume pi r^2 L0. The cylinder is split in two halves,
//   one for each end vertex: an element runs from its vertex a to the midpoint b of the edge, has the
//   volume V = pi r^2 L0 / 2 and acts on the body of its vertex. So the force of an element depends on the
//   velocity of one vertex only, and the velocity derivative is a 3 x 3 block per element (below).
//   The rest length gives the volume and the semi-axes because the rope's material has a fixed volume; the
//   current positions (d->flexvert_xpos) give where the element is, its direction and the cut.
//   A vertex with several edges (a branch) has one element per edge. A vertex whose body is welded to the
//   world, or is a mocap body, has none: the water cannot move it.
//
// What acts on one element (g = opt.gravity, rho = water density)
//   The surface at the element's centre p (the middle of a b) is the plane z = surface in calm water, or
//   the tangent plane of the wave at (p_x, p_y) where a wave zone reaches it, as in hydro_world.c. The
//   plane cuts the straight element a b: the submerged part is the part of the line under the plane, its
//   length fraction f in [0, 1] and its centroid c are exact, and the radius is neglected in the cut (an
//   error of the order of r times the slope of the element to the plane, at the cut only).
//   1. Buoyancy.  F_b = -rho * f * V * g at c, and in a wave the Froude-Krylov force rho f V a_w with the
//      orbital acceleration a_w of the water at c, as for a geom.
//   2. Drag.  MuJoCo's ellipsoid fluid model as hydro_world.c uses it for a geom (hydroViscousForces, with
//      the default coefficients of MuJoCo's geom fluidcoef), for the ellipsoid with semi-axes (r, r, L0/4),
//      whose axis lies along the element. The velocity is that of the vertex's body at p, minus the water's
//      (the current, plus the orbital velocity at c in a wave); the angular velocity of the element is
//      0, because a vertex is a point mass (so there is no Magnus lift and no angular drag; the Kutta lift
//      stays); scaled by f. The ellipsoid's cross-flow area is pi/4 of the cylinder's, as for a capsule
//      geom in MuJoCo's own model. The added-mass terms need an angular velocity and vanish with it; the
//      added-mass inertia is not applied here either (see hydro_world.c).
//   The force of the elements of a body are summed and applied to the body once, at its centre of mass,
//   with mj_applyFT (consecutive elements of one body, as a rope's edges give them).
//
// Velocity derivative. With the submerged length, the water's velocity and the element's direction held
// fixed, the drag of an element depends on the velocity u of the body's point at p only:
// D_F,v = R B R^T with B the 3 x 3 linear block of hydroViscousDerivative, scaled by f, and with
// u = v_com + omega x r (r = p - com) the 6 x 6 D = d[F; T_com] / d[v_com; omega] of mjd_addBodyVelDeriv
// is  [ M, -M [r]x ; [r]x M, -[r]x M [r]x ]  with M = f R B R^T. Buoyancy and the Froude-Krylov force
// stay explicit.
//
// Memory and threads. hydroFlexFill is the only function that writes the cache, and it runs once at
// creation. The other functions allocate nothing (mj_applyFT and mjd_addBodyVelDeriv use the mjData
// stack), read only the cache and the model, and write only the mjData they are given.

#include <stddef.h>

#include <mujoco/mujoco.h>
#include "hydro_drag.h"
#include "hydro_flex.h"


//---------------------------------- building the cache ---------------------------------------------

static const char* hydroFlexName(const mjModel* m, int flex) {
  const char* name = mj_id2name(m, mjOBJ_FLEX, flex);
  return (name && name[0]) ? name : "(unnamed)";
}

// A body that the water can move: not welded to the world, not a mocap body.
static int hydroFlexMoves(const mjModel* m, int body) {
  return m->body_weldid[body] != 0 && m->body_mocapid[body] < 0;
}

// Counts the elements when elem is NULL (and writes a warning for each flex that gets none), else writes
// them to elem.
static int hydroFlexScan(const mjModel* m, const char* instance_name, HydroFlexElem* elem) {
  int count = 0;
  for (int f = 0; f < m->nflex; f++) {
    const mjtNum radius = m->flex_radius[f];
    if (m->flex_dim[f] != 1) {
      if (!elem) {
        mju_warning("robosim.hydrodynamics instance '%s': flex %d ('%s') has dim %d; the water acts on ropes "
                    "(dim 1) only, so it does not act on this flex",
                    instance_name, f, hydroFlexName(m, f), m->flex_dim[f]);
      }
      continue;
    }
    if (!(radius > 0)) {
      if (!elem) {
        mju_warning("robosim.hydrodynamics instance '%s': rope %d ('%s') has radius 0, so it has no volume and "
                    "the water does not act on it; give the flexcomp a radius",
                    instance_name, f, hydroFlexName(m, f));
      }
      continue;
    }

    const int vbase = m->flex_vertadr[f], ebase = m->flex_edgeadr[f];
    for (int e = 0; e < m->flex_edgenum[f]; e++) {
      const mjtNum length = m->flexedge_length0[ebase + e];
      if (!(length > 0)) continue;
      const int end[2] = {vbase + m->flex_edge[2 * (ebase + e)], vbase + m->flex_edge[2 * (ebase + e) + 1]};
      for (int k = 0; k < 2; k++) {
        const int body = m->flex_vertbodyid[end[k]];
        if (!hydroFlexMoves(m, body)) continue;
        if (elem) {
          HydroFlexElem* x = elem + count;
          x->vertex = end[k];
          x->other = end[1 - k];
          x->body = body;
          x->axes[0] = radius;
          x->axes[1] = radius;
          x->axes[2] = 0.25 * length;
          x->volume = 0.5 * mjPI * radius * radius * length;
        }
        count++;
      }
    }
  }
  return count;
}

int hydroFlexCount(const mjModel* m, const char* instance_name) {
  return hydroFlexScan(m, instance_name, NULL);
}

void hydroFlexFill(const mjModel* m, HydroFlexElem* elem) {
  (void)hydroFlexScan(m, "", elem);
}


//---------------------------------- the forces -----------------------------------------------------

// One element in the current state.
typedef struct {
  mjtNum pos[3];          // centre of the element
  mjtNum rot[9];          // frame of the ellipsoid (columns are its axes, the third along the element)
  mjtNum centroid[3];     // centroid of the submerged part
  mjtNum accel[3];        // orbital acceleration of the water at the centroid, when `moving`
  mjtNum lvel[6];         // velocity relative to the water in the ellipsoid's frame: [0; linear]
  int moving;             // a wave zone moves the water at the centroid
} HydroFlexState;

static mjtNum hydroFlexAbs(mjtNum a) { return a < 0 ? -a : a; }

// A rotation whose third column is the unit vector `axis`. The other two columns are any orthonormal pair,
// which does not matter: the ellipsoid is symmetric about its axis.
static void hydroFlexFrame(const mjtNum axis[3], mjtNum rot[9]) {
  int k = 0;
  for (int i = 1; i < 3; i++) {
    if (hydroFlexAbs(axis[i]) < hydroFlexAbs(axis[k])) k = i;
  }
  mjtNum helper[3] = {0, 0, 0}, x[3], y[3];
  helper[k] = 1;  // the coordinate axis the least aligned with `axis`
  mju_cross(x, helper, axis);
  mju_normalize3(x);
  mju_cross(y, axis, x);
  for (int i = 0; i < 3; i++) {
    rot[3 * i + 0] = x[i];
    rot[3 * i + 1] = y[i];
    rot[3 * i + 2] = axis[i];
  }
}

// The state of one element. Returns its submerged length fraction, 0 when it is not under water (then the
// rest of the state is not written).
static mjtNum hydroFlexWater(const mjModel* m, const mjData* d, const HydroWater* water, const HydroFlexElem* e,
                             HydroFlexState* s) {
  const mjtNum* xa = d->flexvert_xpos + 3 * e->vertex;
  const mjtNum* xb = d->flexvert_xpos + 3 * e->other;
  mjtNum axis[3] = {xb[0] - xa[0], xb[1] - xa[1], xb[2] - xa[2]};
  if (!(mju_normalize3(axis) > mjMINVAL)) return 0;

  // the element runs from a to b, the midpoint of the edge
  mjtNum a[3], b[3];
  for (int k = 0; k < 3; k++) {
    a[k] = xa[k];
    b[k] = 0.5 * (xa[k] + xb[k]);
    s->pos[k] = 0.5 * (a[k] + b[k]);
  }

  // the mean surface: the one of the body of water that holds the element's centre (fork change 19), or the
  // world's. An element whose centre is on dry ground or off the grid has no water.
  mjtNum mean = water->surface;
  if (water->surfaces && !hydroSurfaceAt(water->surfaces, s->pos[0], s->pos[1], &mean)) return 0;

  // the surface: the tangent plane of the waves at the element's centre, or the calm plane z = mean.
  // height_* is the height of a and b above the plane, up to a positive factor.
  mjtNum elevation = 0, slope[2] = {0, 0};
  const int wavy = water->waves && hydroWaveAt(water->waves, mean, d->time, s->pos, &elevation, slope, NULL, NULL);
  const mjtNum level = wavy ? elevation : mean;
  const mjtNum height_a = (a[2] - level) - slope[0] * (a[0] - s->pos[0]) - slope[1] * (a[1] - s->pos[1]);
  const mjtNum height_b = (b[2] - level) - slope[0] * (b[0] - s->pos[0]) - slope[1] * (b[1] - s->pos[1]);

  // the submerged part: its fraction of the length and the position of its centroid along a b
  mjtNum fraction, along;
  if (height_a >= 0 && height_b >= 0) return 0;
  if (height_a <= 0 && height_b <= 0) {
    fraction = 1;
    along = 0.5;
  } else {
    // one end is under and the other above the plane; the element meets it at `cut` along a b
    const mjtNum cut = height_a / (height_a - height_b);
    if (height_a < 0) {
      fraction = cut;
      along = 0.5 * cut;
    } else {
      fraction = 1 - cut;
      along = 0.5 * (1 + cut);
    }
  }
  for (int k = 0; k < 3; k++) s->centroid[k] = a[k] + along * (b[k] - a[k]);
  hydroFlexFrame(axis, s->rot);

  // the orbital velocity and acceleration of the water at the centroid, where a wave zone reaches it
  mjtNum orbital[3] = {0, 0, 0};
  s->moving = water->waves && hydroWaveAt(water->waves, mean, d->time, s->centroid, NULL, NULL, orbital, s->accel);

  // the velocity of the body's point at the centre, relative to the water, in the ellipsoid's frame
  mjtNum velocity[6], relative[3];
  mju_transformSpatial(velocity, d->cvel + 6 * e->body, 0, s->pos, d->subtree_com + 3 * m->body_rootid[e->body],
                       NULL);
  for (int k = 0; k < 3; k++) relative[k] = velocity[3 + k] - water->current[k] - orbital[k];
  s->lvel[0] = s->lvel[1] = s->lvel[2] = 0;
  mju_mulMatTVec3(s->lvel + 3, s->rot, relative);
  return fraction;
}

// Adds the force and torque of one element to the sums of its body: `force` in the world frame, `torque` in
// the world frame about the body's centre of mass `com`. Returns 1 when the element is under water.
static int hydroFlexForces(const mjModel* m, const mjData* d, const HydroWater* water, const HydroFlexElem* e,
                           const mjtNum com[3], mjtNum force[3], mjtNum torque[3]) {
  HydroFlexState s;
  const mjtNum fraction = hydroFlexWater(m, d, water, e, &s);
  if (!(fraction > 0)) return 0;

  // buoyancy at the centroid; in a wave with the Froude-Krylov force rho V_sub a_w = -lift a_w
  const mjtNum lift = -water->density * fraction * e->volume;
  mjtNum buoyancy[3];
  for (int k = 0; k < 3; k++) {
    buoyancy[k] = lift * m->opt.gravity[k];
    if (s.moving) buoyancy[k] -= lift * s.accel[k];
  }

  // the drag at the centre, from the linear part of the force in the ellipsoid's frame
  mjtNum lfrc[6] = {0, 0, 0, 0, 0, 0}, drag[3];
  hydroViscousForces(s.lvel, water->density, e->axes, kDefaultCoef, lfrc);
  mju_mulMatVec3(drag, s.rot, lfrc + 3);

  mjtNum lever[3], moment[3];
  for (int k = 0; k < 3; k++) {
    drag[k] *= fraction;
    force[k] += buoyancy[k] + drag[k];
    lever[k] = s.centroid[k] - com[k];
  }
  mju_cross(moment, lever, buoyancy);
  for (int k = 0; k < 3; k++) {
    torque[k] += moment[k];
    lever[k] = s.pos[k] - com[k];
  }
  mju_cross(moment, lever, drag);
  for (int k = 0; k < 3; k++) torque[k] += moment[k];
  return 1;
}

// Adds to D (row-major 6 x 6, d[F; T_com] / d[v_com; omega] in the world frame, with the torque about the
// body's centre of mass `com`, as mjd_addBodyVelDeriv takes it) the derivative of the drag of one element
// (hydroFlexForces) with respect to the velocity of its body. Returns 1 when the element is under water.
static int hydroFlexElemDerivative(const mjModel* m, const mjData* d, const HydroWater* water,
                                   const HydroFlexElem* e, const mjtNum com[3], mjtNum D[36]) {
  HydroFlexState s;
  const mjtNum fraction = hydroFlexWater(m, d, water, e, &s);
  if (!(fraction > 0)) return 0;

  // d force / d velocity in the world frame: M = f R B R^T, with B the linear block of the derivative in
  // the ellipsoid's frame
  mjtNum B[36];
  for (int i = 0; i < 36; i++) B[i] = 0;
  hydroViscousDerivative(s.lvel, water->density, e->axes, kDefaultCoef, B);
  mjtNum RB[9], M[9];
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      mjtNum sum = 0;
      for (int k = 0; k < 3; k++) sum += s.rot[3 * i + k] * B[6 * (3 + k) + 3 + j];
      RB[3 * i + j] = sum;
    }
  }
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      mjtNum sum = 0;
      for (int k = 0; k < 3; k++) sum += RB[3 * i + k] * s.rot[3 * j + k];
      M[3 * i + j] = fraction * sum;
    }
  }

  // the point's velocity is v_com + omega x r = v_com - [r]x omega, r = p - com
  const mjtNum r[3] = {s.pos[0] - com[0], s.pos[1] - com[1], s.pos[2] - com[2]};
  const mjtNum C[9] = {0, -r[2], r[1], r[2], 0, -r[0], -r[1], r[0], 0};
  mjtNum MC[9], CM[9], CMC[9];
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      mjtNum mc = 0, cm = 0;
      for (int k = 0; k < 3; k++) {
        mc += M[3 * i + k] * C[3 * k + j];
        cm += C[3 * i + k] * M[3 * k + j];
      }
      MC[3 * i + j] = mc;
      CM[3 * i + j] = cm;
    }
  }
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      mjtNum sum = 0;
      for (int k = 0; k < 3; k++) sum += C[3 * i + k] * MC[3 * k + j];
      CMC[3 * i + j] = sum;
    }
  }
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      D[6 * i + j] += M[3 * i + j];
      D[6 * i + 3 + j] -= MC[3 * i + j];
      D[6 * (3 + i) + j] += CM[3 * i + j];
      D[6 * (3 + i) + 3 + j] -= CMC[3 * i + j];
    }
  }
  return 1;
}

void hydroFlexCompute(const mjModel* m, mjData* d, const HydroWater* water, int nelem, const HydroFlexElem* elem) {
  int body = -1;      // the body whose sums are being collected; the elements of a body are consecutive
  int touched = 0;    // some element of that body is under water
  mjtNum force[3] = {0, 0, 0}, torque[3] = {0, 0, 0};

  for (int i = 0; i <= nelem; i++) {
    const int next = i < nelem ? elem[i].body : -1;
    if (next != body) {
      if (touched) mj_applyFT(m, d, force, torque, d->xipos + 3 * body, body, d->qfrc_passive);
      body = next;
      touched = 0;
      force[0] = force[1] = force[2] = 0;
      torque[0] = torque[1] = torque[2] = 0;
    }
    if (i < nelem) {
      touched |= hydroFlexForces(m, d, water, elem + i, d->xipos + 3 * body, force, torque);
    }
  }
}

void hydroFlexDerivative(const mjModel* m, mjData* d, const HydroWater* water, int nelem, const HydroFlexElem* elem) {
  int body = -1;      // the body whose derivative is being collected; the elements of a body are consecutive
  int touched = 0;    // some element of that body is under water
  mjtNum D[36];
  for (int i = 0; i < 36; i++) D[i] = 0;

  for (int i = 0; i <= nelem; i++) {
    const int next = i < nelem ? elem[i].body : -1;
    if (next != body) {
      if (touched) mjd_addBodyVelDeriv(m, d, body, D);
      body = next;
      touched = 0;
      for (int k = 0; k < 36; k++) D[k] = 0;
    }
    if (i < nelem) {
      touched |= hydroFlexElemDerivative(m, d, water, elem + i, d->xipos + 3 * body, D);
    }
  }
}
