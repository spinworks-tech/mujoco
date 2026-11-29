# Build smoke test for robosim.hydrodynamics. A project of its own, not part of MuJoCo's build:
# it links the MuJoCo library that the workflow has just built.
#
#   cmake -S robowork/smoke -B build-smoke \
#     -DMUJOCO_INCLUDE_DIR=<MuJoCo include dir> -DMUJOCO_LIBRARY=<libmujoco / mujoco.lib> \
#     [-DMUJOCO_RPATH=<dir>]
#
# MUJOCO_RPATH (optional) is the run-time search path of the executable; macOS needs it because the
# framework build gives the library the install name @rpath/mujoco.framework/Versions/A/...

cmake_minimum_required(VERSION 3.16)
project(hydro_smoke LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(MUJOCO_INCLUDE_DIR "" CACHE PATH "Directory that holds mujoco/mujoco.h")
set(MUJOCO_LIBRARY "" CACHE FILEPATH "The MuJoCo library to link (the import library on Windows)")
set(MUJOCO_RPATH "" CACHE STRING "Run-time search path of the executable")

if(NOT MUJOCO_INCLUDE_DIR OR NOT MUJOCO_LIBRARY)
  message(FATAL_ERROR "Set MUJOCO_INCLUDE_DIR and MUJOCO_LIBRARY.")
endif()

add_executable(hydro_smoke hydro_smoke.c)
target_include_directories(hydro_smoke PRIVATE "${MUJOCO_INCLUDE_DIR}")
target_link_libraries(hydro_smoke PRIVATE "${MUJOCO_LIBRARY}")
if(NOT WIN32)
  target_link_libraries(hydro_smoke PRIVATE m)
endif()
if(MUJOCO_RPATH)
  set_target_properties(hydro_smoke PROPERTIES BUILD_RPATH "${MUJOCO_RPATH}")
endif()
