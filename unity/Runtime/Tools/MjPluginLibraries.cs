// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

using System;
using System.Collections.Generic;
using System.IO;
#if UNITY_WEBGL && !UNITY_EDITOR
using System.Runtime.InteropServices;
#endif
using UnityEngine;

namespace Mujoco {

// Loads the native MuJoCo engine plugin libraries that sit next to the MuJoCo library, before a
// model is compiled. A model that uses a plugin (MJCF <extension><plugin plugin="...">) only
// compiles after the library that registers the plugin has been loaded.
//
// Today that is the hydrodynamics plugin (plugin/hydrodynamics in the MuJoCo fork):
//   Editor, macOS:   Assets/Plugins/Osx/librobosim_hydrodynamics.dylib
//   Editor, Linux:   Assets/Plugins/Linux/librobosim_hydrodynamics.so
//   Editor, Windows: Assets/Plugins/Windows/mujoco/bin/robosim_hydrodynamics.dll
//   Player, Windows: <name>_Data/Plugins/x86_64/robosim_hydrodynamics.dll
//   Player, macOS:   <name>.app/Contents/Plugins/librobosim_hydrodynamics.dylib
//   Player, Linux:   <name>_Data/Plugins/librobosim_hydrodynamics.so (or the x86_64 folder)
// The player paths follow Unity's layout for native plugins and have not been checked in a build.
//
// MjEngineTool calls EnsureLoaded before it loads a model. Code that calls mj_loadXML itself calls
// it first.
public static class MjPluginLibraries {
  private static readonly object _lock = new object();
  private static bool _loaded = false;

#if UNITY_WEBGL && !UNITY_EDITOR
  [DllImport("__Internal", CallingConvention = CallingConvention.Cdecl)]
  private static extern void robosim_register_hydrodynamics_plugin();
#else
  // The library files, relative to the folders below. A library that is not found is skipped: a
  // model without plugins compiles without it, and a model that needs it fails with MuJoCo's own
  // error about the missing plugin.
  private const string _hydrodynamicsMac = "librobosim_hydrodynamics.dylib";
  private const string _hydrodynamicsLinux = "librobosim_hydrodynamics.so";
  private const string _hydrodynamicsWindows = "robosim_hydrodynamics.dll";
#endif

  // Loads the plugin libraries once. Safe to call from every model load. It loads on the main
  // thread (it reads Application.dataPath); if called from another thread before that, it does
  // nothing and the next call from the main thread loads.
  public static void EnsureLoaded() {
    lock (_lock) {
      if (_loaded) {
        return;
      }
#if UNITY_WEBGL && !UNITY_EDITOR
      robosim_register_hydrodynamics_plugin();
      _loaded = true;
      return;
#else
      List<string> candidates;
      try {
        candidates = CandidatePaths();
      } catch (UnityException) {
        return;
      }
      foreach (var path in candidates) {
        // mj_loadPluginLibrary ends the process when the library cannot be opened, so only a file
        // that exists is passed on.
        if (File.Exists(path)) {
          MujocoLib.mj_loadPluginLibrary(path);
          break;  // The candidates are alternative places for one library.
        }
      }
      _loaded = true;
#endif
    }
  }

#if !(UNITY_WEBGL && !UNITY_EDITOR)
  private static List<string> CandidatePaths() {
    var data = Application.dataPath;
    var paths = new List<string>();
    switch (Application.platform) {
      case RuntimePlatform.OSXEditor:
        paths.Add(Path.Combine(data, "Plugins", "Osx", _hydrodynamicsMac));
        break;
      case RuntimePlatform.LinuxEditor:
        paths.Add(Path.Combine(data, "Plugins", "Linux", _hydrodynamicsLinux));
        break;
      case RuntimePlatform.WindowsEditor:
        paths.Add(Path.Combine(data, "Plugins", "Windows", "mujoco", "bin", _hydrodynamicsWindows));
        break;
      case RuntimePlatform.OSXPlayer:
        paths.Add(Path.Combine(data, "Plugins", _hydrodynamicsMac));
        break;
      case RuntimePlatform.LinuxPlayer:
        paths.Add(Path.Combine(data, "Plugins", _hydrodynamicsLinux));
        paths.Add(Path.Combine(data, "Plugins", "x86_64", _hydrodynamicsLinux));
        break;
      case RuntimePlatform.WindowsPlayer:
        paths.Add(Path.Combine(data, "Plugins", "x86_64", _hydrodynamicsWindows));
        break;
    }
    return paths;
  }
#endif
}
}
