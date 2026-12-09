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

#ifndef MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_DRAG_H_
#define MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_DRAG_H_

#include <mujoco/mujoco.h>

// The ellipsoid drag model of hydro_world.c (MuJoCo's own, with the viscosity term set to 0), shared by the
// geoms of hydro_world.c and the rope elements of hydro_flex.c. Both are defined in hydro_world.c; see
// there for the formulas.

// MuJoCo's default fluidcoef: blunt drag, slender drag, angular drag, Kutta lift, Magnus lift.
extern const mjtNum kDefaultCoef[5];

// Adds to lfrc ([torque; force] in the frame of the ellipsoid) the lift and drag on the ellipsoid with
// semi-axes `size` moving with lvel ([angular; linear] relative to the water, in the same frame) through
// water of the given density. coef = blunt, slender, angular, Kutta, Magnus.
void hydroViscousForces(const mjtNum lvel[6], mjtNum density, const mjtNum size[3], const mjtNum coef[5],
                        mjtNum lfrc[6]);

// Adds to B (row-major 6 x 6, rows [torque; force], columns [angular; linear] like lvel) the derivative of
// hydroViscousForces with respect to lvel.
void hydroViscousDerivative(const mjtNum lvel[6], mjtNum density, const mjtNum size[3], const mjtNum coef[5],
                            mjtNum B[36]);

#endif  // MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRO_DRAG_H_
