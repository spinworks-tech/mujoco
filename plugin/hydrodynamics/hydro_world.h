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

// World mode of "robosim.hydrodynamics": the water forces on every moving body of the model, from the
// colliding geoms of each body. See hydro_world.c for the model.
typedef struct HydroWorld HydroWorld;

// Builds the world model for the plugin instance `instance` (named `instance_name` in messages): the
// water density [kg/m^3], the height of the flat surface [m] and the world-frame velocity of the water
// [m/s]. Reads the geometry of the geoms it acts on from `m`, so it must be called after the model is
// compiled. Returns NULL after a warning that names the instance and the reason, for example a geom
// type that has no volume model. The result is freed with hydroWorldDestroy.
HydroWorld* hydroWorldCreate(const mjModel* m, int instance, const char* instance_name,
                             mjtNum density, mjtNum surface, const mjtNum current[3]);

// Adds the water forces of the current state to d->qfrc_passive. Reads only `world` and the model, and
// writes only `d`.
void hydroWorldCompute(const mjModel* m, mjData* d, const HydroWorld* world);

void hydroWorldDestroy(HydroWorld* world);

#endif  // MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_WORLD_H_
