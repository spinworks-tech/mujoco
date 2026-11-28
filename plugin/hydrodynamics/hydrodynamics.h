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

#ifndef MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRODYNAMICS_H_
#define MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRODYNAMICS_H_

// Registers the passive-force plugin "robosim.hydrodynamics" with MuJoCo. Registering the same plugin
// twice is harmless: MuJoCo keeps the first registration.
void hydroRegisterPlugin(void);

#endif  // MUJOCO_PLUGIN_HYDRODYNAMICS_HYDRODYNAMICS_H_
