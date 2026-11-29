# RoboWork native libraries

The workflow `.github/workflows/robowork_natives.yml` builds the native libraries that
`RoboSim/Assets/Plugins` holds from one commit of this fork: MuJoCo and the `robosim.hydrodynamics`
plugin, for macOS, Linux and Windows. Each platform then runs a smoke program and uploads its
libraries as an artifact.

## What it builds

| platform | runner | MuJoCo | plugin |
| --- | --- | --- | --- |
| macOS | `macos-15` | universal `arm64;x86_64`, as MuJoCo's macOS framework (`MUJOCO_BUILD_MACOS_FRAMEWORKS`), install name `@rpath/mujoco.framework/Versions/A/libmujoco.<version>.dylib` | `librobosim_hydrodynamics.dylib` |
| Linux | `ubuntu-22.04`, gcc-12 | x86_64, `libmujoco.so.<version>`, static libstdc++ | `librobosim_hydrodynamics.so` |
| Windows | `windows-2025`, MSVC | x64, `mujoco.dll` | `robosim_hydrodynamics.dll` |

CMake, Release, MuJoCo's default LTO. Only the targets `mujoco` and `hydrodynamics` are built;
samples, simulate, studio, tests and the Python utilities are off. The MuJoCo version is read from
`mjVERSION_HEADER` in `include/mujoco/mujoco.h`; no file here names it. The build fails if the library
it produces has another version in its file name.

The smoke program (`smoke/hydro_smoke.c`, model `smoke/hydro_smoke.xml`) is a small CMake project of
its own. It links the library the job has just built, loads the plugin library from the path it is
given, loads the model (one free box partly under water), steps it 1000 times with `implicitfast` and
exits non-zero if

- the library version differs from the header version,
- the plugin is not registered or has no `passive_dvel` callback,
- the model does not load,
- any `qpos` or `qvel` is not finite,
- `qDeriv` has only zero entries after a step (the plugin's derivative did not reach it).

An artifact is uploaded only when the smoke program passed. The smoke log and, on macOS and Linux, an inspection log
(architectures, install name, dependencies, highest glibc symbol version) are uploaded in a second
artifact `...-logs` in every case.

## How to run it

```
gh workflow run robowork_natives.yml --ref <branch>
```

or push the commit to a branch named `robowork-natives/<name>`. No other push starts it.

The artifacts are named `robowork-natives-<version>-<short sha>-<platform>` (`osx`, `linux`,
`windows`). Download them with `gh run download <run id>` or from the run's page.

## Where each file goes

The artifact folders mirror `RoboSim/Assets/Plugins`:

| artifact file | goes to `RoboSim/Assets/Plugins/` |
| --- | --- |
| `Osx/libmujoco.<version>.dylib` | `Osx/libmujoco.<version>.dylib` |
| `Osx/mujoco.dylib` (a copy of it) | `Osx/mujoco.dylib` |
| `Osx/librobosim_hydrodynamics.dylib` | `Osx/librobosim_hydrodynamics.dylib` |
| `Linux/libmujoco.so.<version>` | `Linux/libmujoco.so.<version>` |
| `Linux/libmujoco.so` (a copy of it) | `Linux/libmujoco.so` |
| `Linux/librobosim_hydrodynamics.so` | `Linux/librobosim_hydrodynamics.so` |
| `Windows/mujoco/bin/mujoco.dll` | `Windows/mujoco/bin/mujoco.dll` |
| `Windows/mujoco/bin/robosim_hydrodynamics.dll` | `Windows/mujoco/bin/robosim_hydrodynamics.dll` |

Replace the files of the same names. When the MuJoCo version changes, the versioned names change
too: remove the old `libmujoco.<old version>.dylib` and `libmujoco.so.<old version>` and add the new
ones through Unity, so that it writes their `.meta` files (see the plugin's README, Unity import
settings).

## Updating MuJoCo

1. Merge the official tag into the `robowork` branch. If lines marked
   `// RoboWork: ... (fork change 15)` conflict, re-apply them.
2. Build and run `engine_plugin_deriv_test` (a full MuJoCo build with tests).
3. Run this workflow on the merged commit.
4. Download the artifacts and install the files as in the table above.
5. Restart the Unity Editor: it keeps the loaded native libraries until it restarts.
