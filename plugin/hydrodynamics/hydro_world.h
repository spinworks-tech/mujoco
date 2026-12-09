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

#ifndef MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_WORLD_H_
#define MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_WORLD_H_

#include <mujoco/mujoco.h>
#include "hydro_surfaces.h"

// Waves of "robosim.hydrodynamics": linear (Airy) waves inside wave zones, from the config attributes
// `waves` and `wave_zones`. See hydro_world.c ("Waves") for the model and the layout of the numbers.
typedef struct HydroWaves HydroWaves;

// Builds the waves from the numbers of the attributes `waves` (nwave numbers) and `wave_zones` (nzone
// numbers) of the instance named `instance_name`. On success it returns 0 and writes the waves to *out,
// or NULL when there are none (no wave components). On malformed numbers (counts that do not fit, a
// fade that is not greater than 0, a zone index out of range, a piece that is not counter-clockwise, a
// negative amplitude, a wavenumber or frequency that is not greater than 0, a direction that is not of
// length 1 within 1e-6) it writes a warning that names the instance, the attribute and the reason, and
// returns -1. The numbers
// are copied; the result is freed with hydroWavesDestroy.
int hydroWavesCreate(const mjtNum* wave, int nwave, const mjtNum* zone, int nzone, const char* instance_name,
                     HydroWaves** out);

void hydroWavesDestroy(HydroWaves* waves);

// The wave at the point `point` (world frame) at the time `time` [s], for the mean surface height
// `surface` [m]. Returns 0 when no wave zone that has waves reaches the point's (x, y) (every envelope of
// such a zone is 0 there): the outputs are then not written and the water there is calm. Otherwise it
// returns 1 and writes each output that is not NULL: the surface height eta [m] and its slope
// (d eta/dx, d eta/dy) at (x, y), and the orbital velocity [m/s] and acceleration [m/s^2] of the water at
// the point.
int hydroWaveAt(const HydroWaves* waves, mjtNum surface, mjtNum time, const mjtNum point[3], mjtNum* elevation,
                mjtNum slope[2], mjtNum velocity[3], mjtNum acceleration[3]);

// World mode of "robosim.hydrodynamics": the water forces on every moving body of the model, from the
// colliding geoms of each body. See hydro_world.c for the model.
typedef struct HydroWorld HydroWorld;

// Builds the world model for the plugin instance `instance` (named `instance_name` in messages): the
// water density [kg/m^3], the height of the mean surface [m], the world-frame velocity of the water
// [m/s], the waves (NULL for calm water) and the water bodies (fork change 19; NULL for one flat surface
// at the height `surface` under the whole world; with bodies `surface` is not read and the water is only
// where a body is). The waves and the bodies are not copied, so they must outlive the world model. Reads
// the geometry of the geoms it acts on from `m`, so it must be called after the model is compiled. Returns
// NULL after a warning that names the instance and the reason, for example a geom type that has no
// volume model. The result is freed with hydroWorldDestroy.
HydroWorld* hydroWorldCreate(const mjModel* m, int instance, const char* instance_name,
                             mjtNum density, mjtNum surface, const mjtNum current[3], const HydroWaves* waves,
                             const HydroSurfaces* surfaces);

// Adds the water forces of the current state to d->qfrc_passive. Reads only `world` and the model, and
// writes only `d`.
void hydroWorldCompute(const mjModel* m, mjData* d, const HydroWorld* world);

// Adds the derivative of the drag, lift and added-mass forces of the current state with respect to qvel to
// d->qDeriv, one mjd_addBodyVelDeriv per body under water (the submerged volume and the water's velocity
// held fixed). Reads only `world` and the model, and writes only `d`.
void hydroWorldDerivative(const mjModel* m, mjData* d, const HydroWorld* world);

void hydroWorldDestroy(HydroWorld* world);

#endif  // MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_WORLD_H_
