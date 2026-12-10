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

#include <mujoco/mjplugin.h>
#include "hydrodynamics.h"

#if defined(_WIN32) && defined(HYDRO_NO_CRT)

// Build without the C runtime (see README.md, "Windows from macOS or Linux"): the loader calls
// DllMain, and the .CRT$XCU section that mjPLUGIN_LIB_INIT relies on is never run. Registering from
// DllMain is what that section does too: it runs while the library is being loaded.
int _fltused = 0;  // the linker looks for this symbol in code that uses floating point

int __stdcall DllMain(void* instance, unsigned long reason, void* reserved) {
  (void)instance;
  (void)reserved;
  if (reason == 1) {  // DLL_PROCESS_ATTACH
    hydroRegisterPlugin();
  }
  return 1;
}

#else

// Registers the plugin when the library is loaded, e.g. by mj_loadPluginLibrary.
mjPLUGIN_LIB_INIT(hydrodynamics) { hydroRegisterPlugin(); }

#ifdef __EMSCRIPTEN__
// Explicit idempotent registration entry point for static WebGL builds where
// dlopen / mj_loadPluginLibrary is unavailable.
void robosim_register_hydrodynamics_plugin(void) { hydroRegisterPlugin(); }
#endif

#endif
