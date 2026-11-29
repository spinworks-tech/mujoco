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

// RoboWork: plugin passive velocity derivative (fork change 15)

#ifndef MUJOCO_SRC_ENGINE_ENGINE_PLUGIN_DERIV_H_
#define MUJOCO_SRC_ENGINE_ENGINE_PLUGIN_DERIV_H_

#include <mujoco/mjdata.h>
#include <mujoco/mjexport.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>

#ifdef __cplusplus
extern "C" {
#endif

// add J'*D*J to qDeriv, J: com Jacobian of body with rows [jacp; jacr] (6 x nv)
//   D = d [force; torque] / d [com velocity; angular velocity], 6x6 row-major, world frame
MJAPI void mjd_addBodyVelDeriv(const mjModel* m, mjData* d, int body, const mjtNum D[36]);

// add (d qfrc_passive / d qvel) of passive plugins to qDeriv
void mjd_pluginPassive_vel(const mjModel* m, mjData* d);

#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_PLUGIN_DERIV_H_
