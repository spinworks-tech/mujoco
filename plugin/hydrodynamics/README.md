# robosim.hydrodynamics

A MuJoCo passive-force plugin for bodies in water: buoyancy, linear and quadratic damping, the
added-mass Coriolis terms, and a constant current. It adds to `qfrc_passive` (`mjPLUGIN_PASSIVE`)
through `mj_applyFT`, so it acts like MuJoCo's own passive forces. MuJoCo's built-in fluid model
(`density` / `viscosity` in `<option>`) stays off; this plugin replaces it for the bodies that use it.

The plugin has two modes. In the per-body mode (below) a body names an instance and the instance
holds the body's coefficients. In the world mode (further down) an instance that no body names acts on
every moving body of the model, from the geometry of the body's colliding geoms and the water's
density alone.

The plugin is plain C11 and knows nothing about any robot. Every value is a config attribute of the
plugin instance.

## Use in MJCF

```xml
<mujoco>
  <extension>
    <plugin plugin="robosim.hydrodynamics">
      <instance name="hull_water">
        <config key="density"           value="1025"/>
        <config key="surface"           value="0"/>
        <config key="current"           value="0.2 0 0"/>
        <config key="volume"            value="0.0113"/>
        <config key="buoyancy_center"   value="0 0 0.02"/>
        <config key="height"            value="0.25"/>
        <config key="linear_damping"    value="13 0 33 0 0 0"/>
        <config key="quadratic_damping" value="141 217 190 1.2 0.7 1.5"/>
        <config key="added_mass"        value="5.5 12.7 14.6 0.12 0.12 0.12"/>
      </instance>
    </plugin>
  </extension>
  <worldbody>
    <body name="hull">
      <freejoint/>
      <geom type="box" size="0.2 0.1 0.1" mass="11.5"/>
      <plugin instance="hull_water"/>
    </body>
  </worldbody>
</mujoco>
```

The plugin is declared in the `<extension>` section and attached to a body with
`<plugin instance="..."/>`. Every body that names the instance gets the forces, each computed from
that body's own pose and velocity. MuJoCo also accepts the implicit form without an `<extension>`
section: `<plugin plugin="robosim.hydrodynamics"><config key="..." value="..."/></plugin>` inside the
body.

Numbers in a config value are separated by spaces. A missing or empty attribute keeps its default.
A malformed value (wrong count, not a finite number, out of range) fails when the model data is
created (`mj_makeData`), with a warning that names the instance and the attribute. MuJoCo itself
rejects an attribute name that is not in the table.

| attribute | unit | default | meaning |
| --- | --- | --- | --- |
| `density` | kg/m^3 | 1000 | water density, greater than 0 |
| `surface` | m | 0 | world height (z) of the flat water surface |
| `current` | m/s | 0 0 0 | world-frame velocity of the water, 3 numbers |
| `volume` | m^3 | 0 | displaced volume of the fully submerged body, at least 0. 0 means no buoyancy |
| `buoyancy_center` | m | 0 0 0 | centre of buoyancy in the body frame, 3 numbers |
| `height` | m | none | vertical extent of the body. Required (greater than 0) when `volume` is above 0 |
| `linear_damping` | N s/m, N m s/rad | 0 x6 | 6 numbers at least 0: surge sway heave roll pitch yaw |
| `quadratic_damping` | N s^2/m^2, N m s^2/rad^2 | 0 x6 | 6 numbers at least 0: surge sway heave roll pitch yaw |
| `added_mass` | kg, kg m^2 | 0 x6 | 6 numbers at least 0: surge sway heave roll pitch yaw |

Water values (`density`, `surface`, `current`) are attributes of the instance, so give the same values
to every instance that should see the same water. A scene that changes its water writes the values
into the MJCF before it compiles.

## World mode

```xml
<mujoco>
  <extension>
    <plugin plugin="robosim.hydrodynamics">
      <instance name="world_water">
        <config key="density" value="1000"/>
        <config key="surface" value="0"/>
        <config key="current" value="0.1 0 0"/>
      </instance>
    </plugin>
  </extension>
  <worldbody>
    <body name="cube">
      <freejoint/>
      <geom type="box" size="0.1 0.1 0.1" density="900"/>
    </body>
  </worldbody>
</mujoco>
```

No body names `world_water`, and nothing else is configured: the cube floats at 0.9 of its height.

An instance is a **world instance** when no body names it, `density` is set explicitly, and none of
`volume`, `buoyancy_center`, `height`, `linear_damping`, `quadratic_damping` and `added_mass` is set.
Only `density`, `surface` and `current` are read (same units as above; `surface` and `current` keep
their defaults 0 and 0 0 0). An instance that no body names and that does not match these rules still
gets the warning "not used by any body", as before (the Unity package turns it into a model-load error;
seen with the previous library). A model can have one world instance: a second one fails `mj_makeData`
with a warning, because both would apply the water to every body.

Which bodies and geoms:

- A body is acted on when it is not welded to the world (`body_weldid != 0`) and not a mocap body.
- A body that names an instance of its own is skipped by the world instance and keeps the per-body
  model above, bit for bit.
- Of a body's geoms the colliding ones count (`geom_contype` or `geom_conaffinity` not 0). Visual-only
  geoms are ignored. A colliding geom of another type than sphere, ellipsoid, box, cylinder, capsule or
  mesh (that is, plane, height field, SDF), a colliding mesh without a convex hull, and a shape with
  no positive volume fail `mj_makeData` with a warning that names the geom.

What acts on one geom (`g` = `opt.gravity`, `rho` = the instance's `density`, `V_sub` = the geom's
volume under the plane `z = surface`, `c` = the centroid of that volume):

1. Buoyancy: `F_b = -rho * V_sub * g` at `c`. It points against the gravity vector.
2. Drag and the added-mass Coriolis terms: MuJoCo's own ellipsoid fluid model (`engine_passive.c`:
   `mj_ellipsoidFluidModel` and `mj_addedMassForces`, with the viscous term `mj_viscousForces` left
   out because no viscosity is configured). The geom is replaced by the ellipsoid with its semi-axes
   (`mju_geomSemiAxes`), the velocity is the geom's velocity minus the current, and the density is the
   water's. The coefficients (blunt, slender, angular drag, Kutta lift, Magnus lift) and the virtual
   mass and inertia are the geom's own `geom_fluid` when it has some (`fluidshape="ellipsoid"`). A geom
   with no `geom_fluid` gets MuJoCo's default `fluidcoef` 0.5 0.25 1.5 1.0 1.0 (`user_init.c:151-155`)
   and the virtual mass and inertia that MuJoCo's `setFluid` (`engine_setconst.c`) computes for its
   shape. Only the Coriolis terms are applied, not the added-mass inertia, like MuJoCo itself.
   Everything in this step is scaled by the submerged fraction `V_sub / V` of the geom.
3. The forces of the geoms of one body are summed and applied to the body once, with `mj_applyFT`
   about the body's centre of mass, into `qfrc_passive`.

The submerged volume `V_sub` and its centroid, per shape (the error is the difference to a reference
at many poses and many heights of the surface, as a share of the geom's own volume, measured by the
standalone harness; "centroid" is as a share of the radius of the sphere that bounds the geom):

| shape | method | volume error, max (mean) | centroid error, max |
| --- | --- | --- | --- |
| sphere | closed form of the cap | 0.0000 % | 0.0000 % |
| ellipsoid | the unit-ball cap, closed form, through the affine map of the ellipsoid | 0.020 % (0.011 %) | 0.10 % |
| box | plane clipping of the 8-vertex polyhedron | 0.0012 % (0.0003 %) | 0.014 % |
| mesh | plane clipping of the convex hull MuJoCo collides with (`mesh_graph`) | 0.25 % (0.071 %), 5-vertex hull; 0.13 % (0.060 %), 10-vertex hull | 1.1 %, 0.50 % |
| cylinder | 24-sided prism, clipped, volume ratio-corrected | 0.17 % (0.011 %); disc r=0.3 h=0.01: 0.19 % (0.087 %) | 0.75 %; disc 0.59 % |
| capsule | 24 sides, 6 rings per hemisphere, clipped, volume ratio-corrected | 0.19 % (0.041 %); thin r=0.02 h=0.5: 0.048 % (0.0049 %) | 0.39 %; thin 0.029 % |

The reference of the sphere is the closed form; of the cylinder and the capsule a slicing along the
geom's axis with 400000 slices; of the ellipsoid and the mesh a fine grid sum, so the errors listed
for those two are limited by the reference as well. The cylinder and the capsule are
approximated by an inscribed polyhedron (a cylinder prism has 0.9886 of its volume, a capsule polyhedron
0.985): the submerged volume is the shape's volume times the clipped part of the polyhedron
(`V_sub = V * clipped / polyhedron volume`), so a fully submerged geom has exactly its own volume and
the polyhedron only shapes the transition. The ellipsoid is exact (the brief for this mode named a
polyhedron; the cap is closed form and cheaper). The numbers of sides and rings (24 and 6) are
resolutions, not physical values.

Limits of the model. Drag is the explicit ellipsoid model: a very light thin body has a small inertia
about its horizontal axes, and an explicit damping `c` on an inertia `I` is stable only for
`c dt / I < 2`. The 0.2 x 0.2 x 0.002 m plate of density 500 kg/m^3 that the PlayMode test uses stays
finite at the 0.002 s step with a largest angular speed of 0.69 rad/s; spun about a horizontal axis at
`dt = 0.002 s` it is stable up to 5.3 rad/s and MuJoCo's instability check fires from 5.5 rad/s, so
such a plate spun faster than that diverges: the plugin neither clamps nor damps it. A body of several
geoms gets the sum of its geoms' forces, so where two geoms of one body overlap their volume is counted
twice.

`hydroWorldCompute` allocates nothing and writes only the `mjData` it is given. The geometry cache of
every acted-on geom (the polyhedra of the box, mesh, cylinder and capsule too) is allocated once in
`init`. The cost of one partially submerged geom per call (the standalone harness, macOS arm64):
0.17 microseconds for a box, 1.1 microseconds for a cylinder, 5.3 microseconds for a capsule; a geom
wholly under or above the surface is found with its bounding sphere and costs no clipping.

## The model

World frame, +Z up, gravity from `opt.gravity`. `nu = [v; w]` is the velocity of the body-frame
origin and the angular velocity, in the body frame (surge, sway, heave, roll, pitch, yaw).
`nu_r` is the velocity relative to the water: `v_r = v - R^T v_c` (`v_c`: the current), `w_r = w`.

1. Buoyancy: `F_b = -rho * V * s * g` at the centre of buoyancy `x + R c`, with the torque of that
   offset about the body origin. `s` is the submerged fraction, `clamp(0.5 + (surface - z_cb) / H, 0, 1)`:
   the displaced volume is taken as spread evenly over the vertical extent `H`, centred on the centre
   of buoyancy, so the part under a flat surface grows linearly with the depth of that extent. It is a
   model, not a mesh intersection, and `H` does not change with the body's attitude. A floating body
   settles where `s = m / (rho V)`, with the water-plane stiffness `rho g V / H`.
2. Damping: `tau_k = -(D_l[k] + D_q[k] |nu_r[k]|) nu_r[k]` for each of the six degrees of freedom,
   in the body frame (Fossen's `-(D_l + D_q(|nu_r|)) nu_r` with diagonal matrices).
3. Added-mass Coriolis: with `a1 = A_v v_r` and `a2 = A_w w_r`, `F = a1 x w_r` and
   `tau = a1 x v_r + a2 x w_r`. The added-mass inertia (`-A d(nu_r)/dt`) is not applied; a model adds it
   to the body's inertia, for example as joint armature.

The full equations are in the comment at the top of `hydrodynamics.c`. The forces are explicit: a stiff
damping on a light body needs a time step below `mass / (D_l + 2 D_q |nu|)`.

`compute` only reads the instance's parsed config (allocated once in `init`) and writes the `mjData` it
is given. It does not allocate, so different `mjData` of one model can be stepped from different threads.

## Files

| file | content |
| --- | --- |
| `hydrodynamics.c`, `hydrodynamics.h` | the plugin and `hydroRegisterPlugin()`; the per-body model |
| `hydro_world.c`, `hydro_world.h` | the world mode: geom selection, submerged volume, buoyancy and drag per geom |
| `register.c` | registers the plugin when the library loads (`mjPLUGIN_LIB_INIT`; on Windows without the C runtime, from `DllMain`) |
| `CMakeLists.txt` | builds target `hydrodynamics` into `mujoco_plugin/` with the other plugins |
| `BUILD.bazel` | the same for Bazel |

The Unity package loads the library before it compiles a model (`MjPluginLibraries`) and keeps the
`<plugin>` elements through import and scene generation (`MjPluginInstance`).

## Build

### With MuJoCo's build

The folder is a subdirectory of the top-level CMake build (`add_subdirectory(plugin/hydrodynamics)`).

```
cmake -S mujoco -B build
cmake --build build --target hydrodynamics
```

The result is `build/lib/mujoco_plugin/librobosim_hydrodynamics.{dylib,so}` or
`robosim_hydrodynamics.dll`. The Bazel target is `//plugin/hydrodynamics:robosim_hydrodynamics`.
Neither build has been run for this plugin (see Not verified).

### The libraries in `RoboSim/Assets/Plugins`

The Unity project ships MuJoCo 4.0.1 as binaries, and the fork's headers say 4.0.0. The plugin uses
only calls and structs that are the same in both, and the macOS arm64 build runs against the shipped
4.0.1 library (see Tested). To keep the plugin's imports identical to what the Editor has loaded, the
libraries were linked against the shipped binaries instead of building MuJoCo again. Run these from the
repository root (`MJ=mujoco`, `P=RoboSim/Assets/Plugins`, `S=mujoco/plugin/hydrodynamics`).

macOS, universal (arm64 and x86_64), installs next to `mujoco.dylib`:

```
clang -arch arm64 -arch x86_64 -mmacosx-version-min=11.0 -dynamiclib -std=c11 -O2 \
  -fvisibility=hidden -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion \
  -I $MJ/include -I $S $S/hydrodynamics.c $S/hydro_world.c $S/register.c $P/Osx/mujoco.dylib \
  -install_name @rpath/librobosim_hydrodynamics.dylib -o $P/Osx/librobosim_hydrodynamics.dylib
```

The library depends on the shipped `libmujoco.4.0.1.dylib` by its install name
(`@rpath/mujoco.framework/Versions/A/libmujoco.4.0.1.dylib`). dyld binds that to the MuJoCo image the
process has already loaded, so the plugin and the Editor use the same MuJoCo.

Linux x86_64, cross-built on macOS with LLVM (`L=/opt/homebrew/opt/llvm/bin`, plus `ld.lld`).
`shim/` holds two empty files, `stdlib.h` and `math.h`: the plugin uses no C library function, and the
build is freestanding.

```
for f in hydrodynamics hydro_world register; do
  $L/clang --target=x86_64-linux-gnu -ffreestanding -fPIC -O2 -std=c11 -fvisibility=hidden \
    -fno-stack-protector -fno-plt -Wall -Wextra -isystem shim -I $MJ/include -I $S -c $S/$f.c -o $f.o
done
ld.lld -shared -soname librobosim_hydrodynamics.so --hash-style=gnu -z noexecstack -z relro -z now \
  --no-undefined hydrodynamics.o hydro_world.o register.o $P/Linux/libmujoco.so.4.0.1 \
  -o $P/Linux/librobosim_hydrodynamics.so
```

On a Linux machine a normal toolchain should work too (not run): `gcc -shared -fPIC -O2 -std=c11 -fvisibility=hidden -I $MJ/include
-I $S $S/hydrodynamics.c $S/hydro_world.c $S/register.c -L <dir of libmujoco.so> -lmujoco -o librobosim_hydrodynamics.so`.
The library has `libmujoco.so.4.0.1` as its only dependency, which the loader finds by name among the
libraries the process already loaded.

Windows x64, cross-built on macOS with LLVM. The import library `mujoco.lib` is made from the exports
of the shipped `mujoco.dll`; the build has no C runtime (`HYDRO_NO_CRT` makes `register.c` provide
`DllMain` and `_fltused`).

```
$L/llvm-readobj --coff-exports $P/Windows/mujoco/bin/mujoco.dll | sed -n 's/^ *Name: //p' > names.txt
(echo "LIBRARY mujoco.dll"; echo "EXPORTS"; cat names.txt) > mujoco.def
$L/llvm-dlltool -m i386:x86-64 -d mujoco.def -l mujoco.lib
for f in hydrodynamics hydro_world register; do
  $L/clang --target=x86_64-pc-windows-msvc -ffreestanding -DHYDRO_NO_CRT -O2 -std=c11 \
    -fno-stack-protector -Wall -Wextra -isystem shim -I $MJ/include -I $S -c $S/$f.c -o $f.obj
done
lld-link /dll /nodefaultlib /machine:x64 /entry:DllMain /subsystem:windows /nologo /opt:ref /opt:icf \
  /out:$P/Windows/mujoco/bin/robosim_hydrodynamics.dll hydrodynamics.obj hydro_world.obj register.obj mujoco.lib
```

With Visual Studio the usual build should work (not run), without `HYDRO_NO_CRT`: `cl /LD /O2 /std:c11 /I %MJ%\include /I %S% %S%\hydrodynamics.c %S%\hydro_world.c %S%\register.c
mujoco.lib /Fe:robosim_hydrodynamics.dll` (the `mujoco.lib` that ships with MuJoCo).

### Unity import settings

Each library is a native plugin that only the matching Editor and standalone platform load, like the
shipped MuJoCo libraries next to it. Add the file through Unity so it writes the `.meta` itself, then
set the platforms in the importer (macOS: Editor with OS OSX and the OSXUniversal player, any CPU;
Linux: Editor with OS Linux and the Linux64 player, x86_64; Windows: Editor with OS Windows and the
Win64 player, x86_64).

## Tested

macOS arm64: a small C program loads the shipped `mujoco.dylib`, then the plugin with
`mj_loadPluginLibrary`, and steps free boxes in water. A neutrally buoyant box with the centre of
buoyancy above the centre of mass stays still and rights itself from a tilt; a box pushed by a constant
force reaches the analytic terminal speed of the linear plus quadratic damping law; a positively
buoyant box settles at its analytic waterline. The same three scenarios run in the PlayMode tests of
the project (`HydrodynamicsPluginTests`).

World mode, macOS arm64, the same kind of C program (the numbers of the standalone harness, time step
0.002 s):

- A uniform cube with only a world instance floats with 0.90037 of its height under the surface at
  density 900 kg/m^3 (expected 0.9), 0.49999 at 500 (0.5) and 0.20023 at 200 (0.2). Denser cubes sink:
  at 1100 kg/m^3 it is at z = -7.02 m with -0.71 m/s after 10 s, at 1500 kg/m^3 at z = -15.4 m.
- A flat box tilted by 30 degrees returns level: 1.81 degrees of tilt left after 2 s, 1.00 after 4 s,
  0.56 after 10 s, at most 0.15 degrees after 40 s.
- A body with an instance of its own next to a world instance: the state and `qfrc_passive` of that body
  are bit-identical to the run without the world instance over 5000 steps, and the world instance acts
  on the other body next to it.
- The 0.2 x 0.2 x 0.002 m plate of density 500 kg/m^3 released 0.3 m below the surface: all values
  finite, largest speed 0.158 m/s and largest angular speed 0.685 rad/s, within +-3e-6 m of the
  waterline over the last 5 s, and at the end 1.9e-4 m/s, 9.4e-4 rad/s and a tilt of 1.8e-5.
- Against MuJoCo's own `fluidshape="ellipsoid"` (default coefficients; a body of a box, a capsule, a
  cylinder, an ellipsoid and a sphere, fully submerged, gravity 0, a current of 0.3 -0.2 0.1 m/s,
  five different velocities): the plugin and MuJoCo differ by at most 2.3e-13 in `qfrc_passive`
  (largest component 1582.4).
- The added-mass virtual mass and inertia of the plugin against MuJoCo's `setFluid`: the worst relative
  difference is 1.5e-14.
- The per-shape errors of the table above.

The four world-mode scenarios run as PlayMode tests of the project too (`HydrodynamicsPluginTests`): all
four pass with the library of this folder installed in `Assets/Plugins/Osx`, and all four fail with
`robosim.hydrodynamics instance 'world_water' is not used by any body` with the library that was
installed before (it rejects an instance no body names).

## Not verified

- The CMake and Bazel builds: no CMake or Bazel was available. The files follow the other plugins.
- The x86_64 slice of the macOS library, the Linux library and the Windows library are built (they link
  without undefined symbols) but have not been run: the shipped MuJoCo does not start under Rosetta,
  and there was no Linux or Windows machine.
- The three PlayMode tests that existed before world mode were not run again with the new library. The
  per-body path was compared with itself only: a body with an instance of its own is bit-identical with
  and without a world instance (new library on both sides), and the harness shows the per-body numbers
  above; there is no run of the previous library against this one on the same per-body model.
- Replacing the library needs a restart of the Unity Editor: the MuJoCo plugin registry refuses a
  second registration of the same name from a different library image, and the operating system keeps
  the first image loaded.
- The player library paths in `MjPluginLibraries` follow Unity's layout for native plugins and have not
  been tried in a built player.
