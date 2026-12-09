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

#ifndef MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_SURFACES_H_
#define MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_SURFACES_H_

#include <mujoco/mujoco.h>

// Water bodies of "robosim.hydrodynamics" (fork change 19): several water surfaces, each a level and a
// region of a grid of square cells in the world plane (the cells of an environment's terrain). From the
// config attribute `surfaces`; see hydro_surfaces.c for the model and the layout of the numbers.
typedef struct HydroSurfaces HydroSurfaces;

// Builds the water bodies from the `n` numbers of the attribute `surfaces` of the instance named
// `instance_name`. On success it returns 0 and writes the bodies to *out (a model with no body at all is
// valid: no water anywhere). On malformed numbers (a grid that is not a whole number of cells of a size
// above 0, a count that does not fit the numbers, a cell outside the grid, a cell that two bodies or one
// body twice list) it writes a warning that names the instance and the reason, and returns -1. The
// numbers are copied; the result is freed with hydroSurfacesDestroy.
int hydroSurfacesCreate(const mjtNum* number, int n, const char* instance_name, HydroSurfaces** out);

void hydroSurfacesDestroy(HydroSurfaces* surfaces);

// The body of water that holds the point (x, y) of the world plane: returns 1 and writes the height of its
// mean surface to *level, or returns 0 when no body holds the point (it is on dry ground or off the grid).
// A cell holds the points of its half-open square [x0 + c cell, x0 + (c + 1) cell) by [y0 + r cell,
// y0 + (r + 1) cell); a point on the far edge of the grid is in the last cell, as the game's own lookup
// of the terrain's cells has it (WaterBodies.TryCellAt).
int hydroSurfaceAt(const HydroSurfaces* surfaces, mjtNum x, mjtNum y, mjtNum* level);

#endif  // MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_SURFACES_H_
