# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# The robosim.hydrodynamics passive-force plugin (buoyancy, damping, added-mass Coriolis, current;
# per body, or for every moving body of the model in world mode).
# Plain C11, no dependency besides MuJoCo itself. The library file is librobosim_hydrodynamics.<ext>
# (robosim_hydrodynamics.dll on Windows), next to the other plugins in mujoco_plugin/.

set(MUJOCO_HYDRODYNAMICS_INCLUDE ${CMAKE_CURRENT_SOURCE_DIR})

set(MUJOCO_HYDRODYNAMICS_SRCS
    hydrodynamics.c
    hydrodynamics.h
    hydro_drag.h
    hydro_flex.c
    hydro_flex.h
    hydro_surfaces.c
    hydro_surfaces.h
    hydro_world.c
    hydro_world.h
    register.c
)

if(EMSCRIPTEN)
  add_library(hydrodynamics STATIC)
else()
  add_library(hydrodynamics SHARED)
endif()
set_target_properties(
  hydrodynamics
  PROPERTIES LIBRARY_OUTPUT_DIRECTORY "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/mujoco_plugin"
             OUTPUT_NAME robosim_hydrodynamics
)
target_sources(hydrodynamics PRIVATE ${MUJOCO_HYDRODYNAMICS_SRCS})
target_include_directories(hydrodynamics PRIVATE ${MUJOCO_HYDRODYNAMICS_INCLUDE})
target_link_libraries(hydrodynamics PRIVATE mujoco)
target_compile_options(
  hydrodynamics
  PRIVATE ${MUJOCO_MACOS_COMPILE_OPTIONS}
          ${EXTRA_COMPILE_OPTIONS}
)
target_link_options(
  hydrodynamics
  PRIVATE
  ${MUJOCO_MACOS_LINK_OPTIONS}
  ${EXTRA_LINK_OPTIONS}
)
