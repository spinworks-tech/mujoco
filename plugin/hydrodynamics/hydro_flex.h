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

#ifndef MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_FLEX_H_
#define MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_FLEX_H_

#include <mujoco/mujoco.h>
#include "hydro_world.h"

// Water forces on ropes (fork change 17): the flexes of dim 1 (a flexcomp dim="1") of a model, in the world
// mode of "robosim.hydrodynamics". See hydro_flex.c for the model.

// One rope element: the half of an edge that belongs to one of its two vertices (an edge has two). The
// cache of everything that does not change while stepping.
typedef struct {
  int vertex;             // index of the element's vertex in d->flexvert_xpos (the element starts there)
  int other;              // index of the vertex at the other end of the edge
  int body;               // id of the body of the vertex: the body the force acts on
  mjtNum axes[3];         // semi-axes of the ellipsoid that stands in for the element
  mjtNum volume;          // volume of the element [m^3]
} HydroFlexElem;

// The water the elements are in: the world instance's density, mean surface height, current and waves.
// With `surfaces` (fork change 19) the water is the bodies of water of that list and `surface` is not read:
// an element is in the body that holds its centre (hydroSurfaceAt) and has no water forces outside every body.
typedef struct {
  mjtNum density;
  mjtNum surface;
  mjtNum current[3];
  const HydroWaves* waves;        // NULL for calm water
  const HydroSurfaces* surfaces;  // NULL for one flat surface under the whole world
} HydroWater;

// The number of elements of the model (the room hydroFlexFill needs). Writes a warning that names the
// instance for each flex that gets no water forces: a flex that is not a rope (dim 2 or 3), a rope with
// radius 0. A vertex whose body is welded to the world or is a mocap body has no elements.
int hydroFlexCount(const mjModel* m, const char* instance_name);

// Writes the elements; `elem` has the room for hydroFlexCount elements.
void hydroFlexFill(const mjModel* m, HydroFlexElem* elem);

// Adds the water forces of the current state to d->qfrc_passive: buoyancy, the Froude-Krylov force in a
// wave, and the drag. Reads only its arguments and the model, and writes only `d`.
void hydroFlexCompute(const mjModel* m, mjData* d, const HydroWater* water, int nelem, const HydroFlexElem* elem);

// Adds the derivative of the drag of the current state with respect to qvel to d->qDeriv, one
// mjd_addBodyVelDeriv per body of the elements (the submerged length and the water's velocity held
// fixed). Reads only its arguments and the model, and writes only `d`.
void hydroFlexDerivative(const mjModel* m, mjData* d, const HydroWater* water, int nelem, const HydroFlexElem* elem);

#endif  // MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_FLEX_H_
