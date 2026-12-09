# robosim.hydrodynamics

A MuJoCo passive-force plugin for bodies in water: buoyancy, linear and quadratic damping, the
added-mass Coriolis terms, a constant current, linear waves inside wave zones (see Waves), and several
bodies of water, each its own level over a region of terrain cells (see Water bodies). It adds
to `qfrc_passive` (`mjPLUGIN_PASSIVE`)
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
| `surface` | m | 0 | world height (z) of the flat water surface; not read when `surfaces` is set |
| `current` | m/s | 0 0 0 | world-frame velocity of the water, 3 numbers |
| `waves` | m, rad/m, rad/s, rad | none (calm water) | 7 numbers per wave component: `zone a k omega dx dy phase` (see Waves) |
| `wave_zones` | m | none | the zones the waves are confined to: per zone its fade width, its convex pieces and its boundary edges (see Waves) |
| `surfaces` | m | none (one flat surface at `surface`) | the bodies of water: the grid `x0 y0 cell columns rows`, then per body `level nRuns` and per run `row column count` (see Water bodies) |
| `volume` | m^3 | 0 | displaced volume of the fully submerged body, at least 0. 0 means no buoyancy |
| `buoyancy_center` | m | 0 0 0 | centre of buoyancy in the body frame, 3 numbers |
| `height` | m | none | vertical extent of the body. Required (greater than 0) when `volume` is above 0 |
| `linear_damping` | N s/m, N m s/rad | 0 x6 | 6 numbers at least 0: surge sway heave roll pitch yaw |
| `quadratic_damping` | N s^2/m^2, N m s^2/rad^2 | 0 x6 | 6 numbers at least 0: surge sway heave roll pitch yaw |
| `added_mass` | kg, kg m^2 | 0 x6 | 6 numbers at least 0: surge sway heave roll pitch yaw |

Water values (`density`, `surface`, `current`, `waves`, `wave_zones`, `surfaces`) are attributes of the instance,
so give the same values to every instance that should see the same water. A scene that changes its water writes the values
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
Only `density`, `surface`, `current`, `waves` and `wave_zones` are read (same units as above; the
others keep their defaults: `surface` 0, `current` 0 0 0, no waves). An instance that no body names and that does not match these rules still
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
volume under the water surface, `c` = the centroid of that volume). The surface is the plane
`z = surface`, or, where a wave zone reaches the geom's origin, the tangent plane of the wave surface
there (see Waves):

1. Buoyancy: `F_b = -rho * V_sub * g` at `c`. It points against the gravity vector. In a wave also the
   Froude-Krylov force `rho * V_sub * a_w` at `c` (`a_w`: the orbital acceleration of the water at `c`).
2. Drag and the added-mass Coriolis terms: MuJoCo's own ellipsoid fluid model (`engine_passive.c`:
   `mj_ellipsoidFluidModel` and `mj_addedMassForces`, with the viscous term `mj_viscousForces` left
   out because no viscosity is configured). The geom is replaced by the ellipsoid with its semi-axes
   (`mju_geomSemiAxes`), the velocity is the geom's velocity minus the water's (the current, plus the
   orbital velocity `u_w` at `c` in a wave), and the density is the water's. The coefficients (blunt, slender, angular drag, Kutta lift, Magnus lift) and the virtual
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
resolutions, not physical values. The table is for the level surface; the tilted surface of a wave is
clipped with the same methods, and its errors are under Waves.

Limits of the model. Drag is the ellipsoid model, and its derivative goes to `qDeriv` (see Velocity
derivative): with the `implicit` and `implicitfast` integrators the drag is implicit, with Euler and
RK4 it is explicit. A very light thin body has a small inertia about its horizontal axes, and an
explicit damping `c` on an inertia `I` is stable only for `c dt / I < 2`. With the drag explicit, the
0.2 x 0.2 x 0.002 m plate of density 500 kg/m^3 that the PlayMode test uses stays finite at the 0.002 s
step with a largest angular speed of 0.69 rad/s; spun about a horizontal axis at `dt = 0.002 s` it is
stable up to 5.3 rad/s and MuJoCo's instability check fires from 5.5 rad/s, so with Euler or RK4 such a
plate spun faster than that diverges: the plugin neither clamps nor damps it. With `implicitfast` the
same plate spun at 50 rad/s settles at its waterline (see Tested). A body of several geoms gets the sum
of its geoms' forces, so where two geoms of one body overlap their volume is counted twice.

`hydroWorldCompute` allocates nothing and writes only the `mjData` it is given. The geometry cache of
every acted-on geom (the polyhedra of the box, mesh, cylinder and capsule too) is allocated once in
`init`. The cost of one partially submerged geom per call (the standalone harness, macOS arm64):
0.17 microseconds for a box, 1.1 microseconds for a cylinder, 5.3 microseconds for a capsule; a geom
wholly under or above the surface is found with its bounding sphere and costs no clipping. The cost in
a wave is under Waves.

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

Where a wave zone reaches the centre of buoyancy (see Waves), the surface in `s` is the wave's
elevation `eta` at the centre of buoyancy, the water's velocity `v_c` is the current plus the orbital
velocity `u_w` there, and the Froude-Krylov force `rho * V * s * a_w` acts at the centre of buoyancy
too, with its torque about the body origin.

The full equations are in the comment at the top of `hydrodynamics.c`. All forces are computed
explicitly, like MuJoCo's own passive forces. Buoyancy and the Froude-Krylov force stay explicit. The
velocity forces of both modes (the damping and the added-mass Coriolis terms of a body's own instance;
the drag, lift and added-mass terms of world mode) add their velocity derivative to `qDeriv` (next
section), so MuJoCo's implicit integrators treat them implicitly.

`compute` only reads the instance's parsed config (allocated once in `init`) and writes the `mjData` it
is given. It does not allocate on the heap (its scratch is on the `mjData` stack), so different `mjData`
of one model can be stepped from different threads.

## Velocity derivative

Fork change 15. Explicitly, a drag `c` on a body of mass `m` multiplies its velocity by `1 - h c / m`
every step (`h = opt.timestep`). For `h c / m > 2` that factor is below -1, and the velocity grows
without bound. A thin plate is one example of such a light body. MuJoCo's `implicit` and
`implicitfast` integrators solve `(M - h qDeriv) qacc = qfrc`, where `qDeriv` is the derivative of
the forces with respect to `qvel` (`mj_implicitSkip`, `engine_forward.c:2479` and `:2491`). The
plugin's `passive_dvel` adds the derivative of its velocity forces to `qDeriv`. With these
integrators, the same drag then scales the velocity by `1 / (1 + h c / m)` per step, for any `h`. The
velocity that a constant force holds is the drag law's.

The symbols, all in the world frame and at the body's centre of mass `xipos`:

| symbol | what it is |
| --- | --- |
| `V = [v_com; omega] = J qvel` | the velocity of the centre of mass and the angular velocity; `J = [jacp; jacr]` comes from `mj_jacBodyCom` (6 x nv) |
| `f = [F; T_com]` | the body's velocity wrench, with the torque about the centre of mass |
| `D = df/dV` | 6 x 6, row-major, analytic |

For each body, `mjd_addBodyVelDeriv(m, d, body, D)` (fork change 15, `engine_plugin_deriv.c`) adds
`J^T D J` to `qDeriv`, on the rows and columns of the body's dofs and their ancestors. A body welded to
the world adds nothing.

A body's own instance. `D` comes from the body-frame derivative `K = d tau / d nu_r` of the damping and
the added-mass Coriolis terms (`hydroVelocityDerivative`):

- The damping is on the diagonal: `-(D_l[k] + 2 D_q[k] |nu_r[k]|)`.
- The added-mass terms, by the product rule:
  - `dF/dv_r = -[w_r]x A_v`
  - `dF/dw_r = [a1]x`
  - `dtau/dv_r = [a1]x - [v_r]x A_v`
  - `dtau/dw_r = [a2]x - [w_r]x A_w`
- To get `D` (`hydroComDerivative`), `K` is moved to the centre of mass and the world frame:
  `D = T^T K T`, with `T = [R^T, R^T [r]x; 0, R^T]` and `r = xipos - xpos`. `nu_r = T V - [R^T v_c; 0]`,
  and the wrench at the body origin `tau` is `f = T^T tau` at the centre of mass.

The submerged fraction `s` scales only the buoyancy, so `K` does not depend on it. A body with no
damping and no added mass adds nothing.

World mode. Per geom, `B` is the derivative of the geom's drag, lift and added-mass forces with
respect to the geom-frame velocity, in the layout of `mjd_ellipsoidFluid` (`engine_derivative.c`): rows
`[torque; force]`, columns `[angular; linear]`. `hydroAddedMassDerivative` and `hydroViscousDerivative`
in `hydro_world.c` write it from the plugin's own force formulas, with the same intermediate values.
`compute` scales the geom's forces by `fraction = scale * V_sub / V`, so `B` is scaled by it too. The
geom-frame velocity is `G V`, with `G = [0, R^T; R^T, -R^T [r]x]`, `R` the geom's rotation and
`r = geom_xpos - xipos`, and the geom's wrench at the body's centre of mass is `G^T lfrc`. So each
geom under water adds `G^T (fraction B) G` to its body's `D`. Each body with a geom under water then
gets one `mjd_addBodyVelDeriv`. A geom above the water adds nothing.

Held fixed in both modes: the water density, the water's velocity (the current and the orbital
velocity of the waves) and the submerged fraction. Buoyancy and the Froude-Krylov force depend on the
pose and the time only, and they stay explicit. `D` is computed again from the state in every
`passive_dvel` call, the same way `compute` gets the forces. The plugin keeps no cache.

With `implicitfast`, `mjd_addBodyVelDeriv` replaces `D` with `(D + D^T) / 2`, like MuJoCo's fluid
model (`mjd_ellipsoidFluid`). It does not do so for a body whose root is a free rigid subtree
(`mj_isFreeBody`): those get MuJoCo's local unsymmetric 6 x 6 solve. On the 20-link chain of Tested,
the dropped antisymmetric part bends the chain slightly. `implicit` uses `D` as it is.

Euler, RK4 and the discrete integrator do not read `qDeriv`, so with them the forces stay explicit, as
before fork change 15.

### Cost

The standalone harness on an Apple M2 Max with `implicitfast`, the whole `mj_step` in microseconds per
step, best of 7 runs of 20,000 steps. The reference is the plugin without `passive_dvel`, whose
forces are bit for bit the same (see Tested):

| model | nv | wet bodies | without the derivative | with it |
| --- | --- | --- | --- | --- |
| free box with an own instance (damping, a current) | 6 | 1 | 1.21 | 1.52 |
| free box in a world instance, at the surface | 6 | 1 | 1.41 | 1.96 |
| free base and 19 hinge links, each with an own instance | 25 | 20 | 18.3 | 32.0 |
| the same chain in a world instance, every link under water | 25 | 20 | 13.0 | 30.7 |

Per wet body and step, the derivative costs `mj_jacBodyCom` and `J^T D J` over the body's chain of
dofs. It grows with the depth of the body in the tree.

## Waves

```xml
<instance name="world_water">
  <config key="density"    value="1000"/>
  <config key="surface"    value="0"/>
  <config key="waves"      value="0 0.1 0.6283185307179586 2.482701106928334 1 0 0"/>
  <config key="wave_zones" value="1 1  4 -50 -50 50 -50 50 50 -50 50
                                   4 -50 -50 50 -50  50 -50 50 50  50 50 -50 50  -50 50 -50 -50"/>
</instance>
```

One wave of amplitude 0.1 m and length 10 m (`k = 2 pi / 10`, `omega = sqrt(g k)` for `g = 9.81`)
runs along +x in a square of 100 m around the origin, and rises to its full height over the first metre
inside the square's edges.

The attributes `waves` and `wave_zones` add linear (Airy) deep-water waves: a sum of components, each
confined to a wave zone (Newman, "Marine Hydrodynamics", 1977, ch. 6.2-6.3; DNV-RP-C205, 2010,
sec. 3.2.2). Without them, or without a wave component, the plugin computes what it did before. Outside
every zone that has waves its forces are those of calm water, bit for bit (see Tested).

### Layout of the numbers

MuJoCo world frame, z up. The numbers are separated by blanks (spaces, tabs or line breaks).

- `waves`: 7 numbers per component, `zone a k omega dx dy phase`: the 0-based index of its zone in
  `wave_zones`, the amplitude [m], the wavenumber [rad/m], the angular frequency [rad/s], the unit
  direction of travel `(dx, dy)`, and the phase [rad].
- `wave_zones`: per zone `fade nPieces`, then per piece `nCorners x1 y1 ... xn yn` (a convex polygon,
  its corners counter-clockwise seen from +z), then `nEdges`, then per edge `x1 y1 x2 y2`: the edges of
  the boundary of the pieces' union (the piece edges that two pieces do not share). `fade` [m] is the
  width of the band along that boundary in which the waves rise to their full height.

The plugin reads the numbers with its own parser, which does not depend on the locale (a decimal point,
an optional exponent with `e` or `E`). It checks them in `init` and fails with a warning that names the
instance, the attribute and the reason for:

- a count of `waves` numbers that is not a multiple of 7;
- a zone index that is not a whole number naming one of the zones (so `waves` without `wave_zones` fails);
- a negative amplitude, a wavenumber or an angular frequency that is not greater than 0, or a direction
  `(dx, dy)` whose length differs from 1 by more than 1e-6 (another length would scale the wavenumber
  along it);
- a fade that is not greater than 0;
- a piece count below 1, a corner count below 3, an edge count below 1, or a count that is not a whole
  number;
- a piece that is not counter-clockwise (its signed area is not positive);
- numbers that end inside the corners or the edges (a number left over after the last zone starts a
  zone of its own and fails as one);
- a value that is not a finite number.

The compiler already creates the model's data, so a malformed wave config fails `mj_loadXML`
(`plugin->init failed`) after the warning. Beyond those signs and the direction's length, the physics of
a component is not checked: the amplitude, wavenumber and frequency are used as given (the plugin does
not impose `omega^2 = g k`, nor a limit on the steepness `a k`). Neither is the convexity of a piece
beyond the sign of its area, nor whether the edges are the boundary of the pieces.

### The wave model

For a point `(x, y, z)` at the time `t = d->time`, with the mean surface `s = surface`:

| quantity | formula |
| --- | --- |
| envelope of a zone | `e = 0` outside all its pieces; inside, with `D` the distance from `(x, y)` to the nearest boundary edge, `u = clamp(D / fade, 0, 1)` and `e = u^2 (3 - 2u)` |
| phase | `theta = k (dx x + dy y) - omega t + phase` |
| elevation | `eta = s + sum e a cos(theta)` |
| slope | `grad eta = sum e (-a k sin(theta)) (dx, dy)` |
| depth decay | `f = exp(k min(z - s, 0))` |
| orbital velocity | `u_w = sum e a omega f (dx cos(theta), dy cos(theta), sin(theta))` |
| orbital acceleration | `a_w = sum e a omega^2 f (dx sin(theta), dy sin(theta), -cos(theta))` |

World mode, per geom (`p`: the geom's origin, `geom_xpos`):

1. The surface is the tangent plane of the wave surface at the geom: the plane through
   `(p_x, p_y, eta(p))` with the normal `(-d eta/dx, -d eta/dy, 1)`.
2. `V_sub` and its centroid `c` come from clipping the geom with that plane. The sphere and the
   ellipsoid keep the closed-form cap (the tilted plane is a plane in the unit ball's coordinates too).
   The polyhedra of the box, the mesh, the cylinder and the capsule are turned into the plane's frame
   (z along its normal) and clipped there as for a level surface.
3. Buoyancy `-rho V_sub g` at `c`; the Froude-Krylov force `rho V_sub a_w(c)` at `c`; drag and the
   added-mass Coriolis terms on the geom's velocity relative to `current + u_w(c)`, scaled by
   `V_sub / V` as in calm water.

The wave sum runs twice per geom, never per polyhedron vertex: at `p` for the surface, and at `c` for
the water's motion when the geom is under water.

Per-body instance: `eta`, `u_w` and `a_w` at the centre of buoyancy `x + R c` replace the surface and add
to the current in the model above, and the Froude-Krylov force `rho V s a_w` acts there.

### Limits

- One plane per geom: the wave's curvature over a geom is left out. This holds for a geom shorter than
  about a tenth of the shortest wavelength. A longer geom gets the buoyancy of the tangent plane at its
  origin: a hull half a wave long sees one tilted plane, not a crest and a trough.
- A per-body instance sees the water at one point, its centre of buoyancy, and keeps its submerged
  fraction of a body with vertical walls: the wave's slope does not tilt its buoyancy.
- The exciting force is the Froude-Krylov force alone, the pressure of the undisturbed wave. Diffraction
  (the wave the body scatters) and radiation (wave damping, the added mass's inertia in the wave) are
  not modelled. This holds for bodies small against the wavelength.
- The envelope's own gradient is left out of the slope and of the orbital motion: in the fade band the
  surface's tilt does not follow its rising height.
- Linear theory in deep water, to first order in the amplitude. The depth decay is 1 above the mean
  surface. The Froude-Krylov force uses the local acceleration `a_w`; the convective part `(u . grad) u`
  of the water's acceleration, of second order (for these waves a steady upward `k a^2 omega^2 e^(2kz)`
  per unit mass), is left out. A neutrally buoyant body under waves therefore sinks slowly: the
  0.1 m sphere 1 m deep under a wave of `a = 0.05 m`, `k = 1 rad/m` was 0.015 m below the bottom of its
  orbit after two periods. Waves are not limited in steepness and do not break.

### Cost

The standalone harness, macOS arm64, microseconds per call of the submerged volume of one partly
submerged geom:

| shape | level surface | tilted surface |
| --- | --- | --- |
| sphere | 0.012 | 0.027 |
| ellipsoid | 0.012 | 0.026 |
| box | 0.161 | 0.199 |
| mesh | 0.117 | 0.148 |
| cylinder | 1.129 | 1.145 |
| capsule | 5.55 | 5.47 |

The wave sum, one zone of 16 components: 0.149 microseconds for the surface and the slope, 0.294 with
the orbital velocity and acceleration, and 0.0046 at a point outside the zone. So a
partly submerged geom in a zone of 16 components costs about 0.45 to 0.5 microseconds more than in calm
water, and a geom outside every zone about 0.01 microseconds more. The sum grows with the components of
the zones that reach the point, and the envelope with the corners and boundary edges of those zones.
`init` allocates the waves once; `compute` allocates nothing.

### Math functions

The plugin uses no C library function (the Linux and Windows builds are freestanding):

- `sin` and `cos` come from MuJoCo's exported `mju_axisAngle2Quat`: the quaternion of the turn by
  `2 theta` about z is `(cos theta, 0, 0, sin theta)`, and MuJoCo halves the angle exactly, so they are
  the values of the C library MuJoCo was built with. On macOS arm64 the shipped `mujoco.dylib` calls
  `__sincos_stret`: the plugin's values are bit-equal to it in all of 2e7 angles in [-10, 10] and
  [-1e4, 1e4]; separate `sin` and `cos` of the C library differ from them in 13,873 of those angles, by
  at most 1 ulp. Not measured on Linux and Windows.
- `exp` is the plugin's own (`hydroExp`: the reduction of Cody and Waite and the Taylor series to
  `r^13 / 13!`). Against the C library's `exp` on macOS arm64, 2e7 arguments each in [-746, 0], [-40, 0]
  and [-1, 0] (it is only called with arguments of at most 0): at most 1.000 ulp, mean 0.06 ulp, 94 %
  bit-equal.
- The square root of the distance to a zone's edge is the plugin's `hydroSqrt`, within 1 ulp of the C
  library's `sqrt` on [0, 1e4].

## Ropes

Fork change 17. MuJoCo 4 has no cable plugin: a rope is a `flexcomp` of `dim="1"` (a chain of vertex
bodies with slide joints, the flex between them and, with `<edge equality="true"/>`, the constraint that
keeps each edge its length). A rope has no geom, so the geoms of world mode never saw it and the water
did not act on it. The world instance now acts on every flex of dim 1 that has a radius:

```xml
<body name="hook" pos="0 0 1">
  <flexcomp name="rope" type="grid" dim="1" count="21 1 1" spacing="0.5 1 1" pos="5 0 0"
            radius="0.01" mass="5">
    <edge equality="true"/>
    <pin id="0"/>
  </flexcomp>
</body>
```

The rope's edge is a cylinder of the flex's `radius` and the edge's rest length `L0`
(`flexedge_length0`), split in two halves: each end vertex gets the half next to it, a segment from the
vertex to the midpoint of the edge of volume `pi r^2 L0 / 2`, and the water's force on it acts on the
body of that vertex. A vertex with several edges has one element per edge. An element whose body is
welded to the world or is a mocap body is skipped.

On one element, with the water cut as for a geom (the plane `z = surface`, or the tangent plane of the
wave at the element's centre where a wave zone reaches it):

- Buoyancy `rho f V g`, upward, at the centroid of the submerged part; `f` is the fraction of the
  element's length under the plane, exact for the straight element. In a wave the Froude-Krylov force
  acts too. The radius is neglected in the cut (an error at the cut only, of the order of `r` times the
  slope of the element to the plane).
- Drag from MuJoCo's ellipsoid fluid model, with the default coefficients, for the ellipsoid of
  semi-axes `(r, r, L0/4)` whose long axis lies along the element, on the velocity of the vertex's point
  relative to the water (the current, and the orbital velocity in a wave), scaled by `f`. A vertex is a
  point mass, so the element has no angular velocity: no Magnus lift and no angular drag (the Kutta lift
  stays). The ellipsoid's cross-flow area is `pi/4` of the cylinder's, as for a capsule geom in MuJoCo's
  own model, so the rope's drag across the flow is that of the ellipsoid, not of a cylinder.
- The velocity derivative goes to `qDeriv` as for a geom (a 3 x 3 block per element, moved to the
  body's centre of mass), so the `implicit` and `implicitfast` integrators treat the drag implicitly.
  Buoyancy stays explicit.

Limits. The water does not act on a flex of dim 2 or 3 (the plugin warns once at creation, naming the
flex) or on a rope with radius 0. There is no added-mass inertia for a rope (a vertex has none; the
rope's own mass is its mass). The rope's volume is the rest volume: a stretched edge does not displace
more. The air has no drag on a rope, because MuJoCo's own medium model needs geoms: a rope above the
surface swings without damping. The drag coefficients are MuJoCo's defaults, not a measured rope's.
The Unity package imports the `flexcomp` element (`MjFlexcomp`, fork change 18) and writes it back; the
compiled form that MuJoCo saves (`<deformable><flex>` with the vertex bodies written out) is not
imported.

## Water bodies

Fork change 19. The water of an environment is not one flat surface under everything: a lake at 12 m and a
sea at 0 m can be in the same scene. The attribute `surfaces` replaces the one surface at `surface` by a list
of bodies of water, each a mean surface height and the region of the world plane it lies over. The region is a
set of cells of a grid of square cells: the cells of the environment's terrain whose ground the body's level
floods (the game's flood fill, `WaterBodies.cs`). One density and one current are the instance's, for all
bodies, and the waves are the instance's, one list of zones for all bodies, as before.

```xml
<config key="surfaces" value="-1 -1 0.5 8 4
                              0.1 4   0 0 4  1 0 4  2 0 4  3 0 4
                              0.4 4   0 5 3  1 5 3  2 5 3  3 5 3"/>
```

Layout of the numbers (MuJoCo world frame, separated by blanks):

| numbers | meaning |
| --- | --- |
| `x0 y0 cell columns rows` | the grid: the corner with the smallest x and y [m], the side of a cell [m] (greater than 0), and the number of cells along x and along y (whole, at least 1) |
| per body: `level nRuns` | the height of its mean surface [m] (any number), and its number of runs (whole, at least 1) |
| per run: `row column count` | `count` cells of one row of the grid, from `column` (whole; `0 <= row < rows`, `0 <= column`, `1 <= count`, `column + count <= columns`) |

The cell `(column, row)` is the square from `(x0 + column cell, y0 + row cell)` to the corner a cell further
along both. For a terrain centred on the origin `x0 = -columns cell / 2` and `y0 = -rows cell / 2` (the
game's z is MuJoCo's y). A cell belongs to at most one body. The plugin refuses the model, with a warning that
names the body and the number, for a grid that is not a whole number of cells of a size above 0, a run count
that does not fit the numbers, a run outside the grid, and a cell that two bodies (or one body twice) hold. A
grid with no body is valid: there is no water anywhere. At most 65535 bodies and 4194304 cells (2 bytes for
each cell are kept) are read; the game writes at most 16 bodies.

Which body a point is in. `hydroSurfaceAt(x, y)` finds the cell that holds `(x, y)` and its body, or none: no
body at a point on dry ground or off the grid. A cell is the half-open square of its corner, so a point on the
edge between two cells is in the cell with the larger coordinates, and a point on the far edge of the grid is in
the last cell, as `WaterBodies.TryCellAt` has it. Bodies of water are never next to each other by an edge of
their cells (the ground between them is dry, or one would flood the other), so a point has one body or none.

What acts where.

- A geom (world mode) is in the body that holds the centre of its volume: the polyhedron's centroid in the
  geom frame at the geom's own pose, or the geom origin of a sphere or an ellipsoid. It is not the centroid of
  the submerged part, so the choice does not depend on the water, and is the same for the buoyancy, the drag
  and their derivative. The geom is clipped by that body's mean surface (the plane `z = level`, or the tangent
  plane of the waves over it) as for one flat surface. The part of the geom that hangs over the edge of its body is not cut off: a geom that
  stands with its centre in the body floats with all of its volume under the level, even where it reaches
  over dry ground, and one whose centre is on dry ground gets no water forces at all, however much of it
  reaches over water. A geom off the grid gets none either.
- A rope element is in the body that holds its centre, with the same rules.
- The centre of buoyancy `p` of a body with an instance of its own is in the body that holds `(p_x, p_y)`: that
  body's level is `surface` for its submerged fraction and its waves. Where no body holds `p` there is no
  buoyancy and no wave at `p`; the damping and the added mass are not water forces here and stay as they are in
  every state (a body above the surface keeps them as well).
- The waves, their depth decay `exp(k min(z - s, 0))` and the water's velocity use the body's level as the mean
  surface `s`.

Without `surfaces` nothing here is read, and the forces are those of one flat surface, bit for bit; one body
that covers the whole grid is the flat surface of its level, bit for bit (both are tested).

Limits. The wave zones are one list for the instance, so a game that raises waves on several bodies writes
one zone list and its footprints (the game takes the first body's level as the reference for them). The level of
a body does not change in time; a tide is not modelled. A geom or an element that moves from one body to another
(or onto dry ground) changes its force at once, with no blend over the edge: the decision is by one point.

## Files

| file | content |
| --- | --- |
| `hydrodynamics.c`, `hydrodynamics.h` | the plugin and `hydroRegisterPlugin()`; the per-body model |
| `hydro_world.c`, `hydro_world.h` | the world mode: geom selection, submerged volume, buoyancy and drag per geom; the waves of both modes |
| `hydro_flex.c`, `hydro_flex.h` | the ropes (flexes of dim 1) in world mode: elements, buoyancy, drag and its velocity derivative |
| `hydro_surfaces.c`, `hydro_surfaces.h` | the bodies of water (attribute `surfaces`): parse, check, and the lookup of the body that holds a point |
| `hydro_drag.h` | the viscous drag of the ellipsoid model, shared by `hydro_world.c` and `hydro_flex.c` |
| `register.c` | registers the plugin when the library loads (`mjPLUGIN_LIB_INIT`; on Windows without the C runtime, from `DllMain`) |
| `CMakeLists.txt` | builds target `hydrodynamics` into `mujoco_plugin/` with the other plugins |
| `BUILD.bazel` | the same for Bazel |

The Unity package loads the library before it compiles a model (`MjPluginLibraries`) and keeps the
`<plugin>` elements through import and scene generation (`MjPluginInstance`), and the `<flexcomp>`
element of a rope (`MjFlexcomp`).

## Build

### With MuJoCo's build

The folder is a subdirectory of the top-level CMake build (`add_subdirectory(plugin/hydrodynamics)`),
and so is its test (`test/plugin/hydrodynamics`, registered in `test/CMakeLists.txt`). The plugin needs
fork change 15 (`passive_dvel` and `mjd_addBodyVelDeriv`), so it builds only against the fork's MuJoCo.
The builds here were made with LTO off:

```
cmake -S mujoco -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DMUJOCO_ENABLE_LTO=OFF
cmake --build build --target hydrodynamics hydrodynamics_test
ctest --test-dir build -R HydrodynamicsDerivativeTest
```

The result is `build/lib/mujoco_plugin/librobosim_hydrodynamics.{dylib,so}` or
`robosim_hydrodynamics.dll`. The test finds the plugin through `MUJOCO_PLUGIN_DIR`, which `ctest` sets.
Run without it, the test binary fails to load its models. The Bazel targets are
`//plugin/hydrodynamics:robosim_hydrodynamics` and `//test/plugin/hydrodynamics:hydrodynamics_test`.
Bazel has not been run for either (see Not verified).

### The libraries in `RoboSim/Assets/Plugins`

The MuJoCo 4.0.1 that the Unity project shipped has no `passive_dvel` and no `mjd_addBodyVelDeriv`, so
the plugin does not load against it. On macOS the Editor therefore runs the fork's MuJoCo, built as the
universal framework:

```
cmake -S mujoco -B build_osx -G Ninja -DCMAKE_BUILD_TYPE=Release -DMUJOCO_ENABLE_LTO=OFF \
  -DMUJOCO_BUILD_MACOS_FRAMEWORKS=ON "-DCMAKE_OSX_ARCHITECTURES=arm64;x86_64" \
  -DMUJOCO_BUILD_EXAMPLES=OFF -DMUJOCO_BUILD_SIMULATE=OFF -DMUJOCO_BUILD_TESTS=OFF \
  -DMUJOCO_BUILD_STUDIO=OFF -DMUJOCO_TEST_PYTHON_UTIL=OFF
cmake --build build_osx --target mujoco hydrodynamics
```

(Offline, `-DFETCHCONTENT_FULLY_DISCONNECTED=ON` and `-DFETCHCONTENT_SOURCE_DIR_<NAME>=<dir>` for
lodepng, marchingcubecpp, miniz, qhull, tinyxml2, tinyobjloader and ccd point it at sources that an
earlier build already fetched.)

The file `build_osx/lib/mujoco.framework/Versions/A/libmujoco.4.0.1.dylib` is installed twice, as
`RoboSim/Assets/Plugins/Osx/libmujoco.4.0.1.dylib` and as `mujoco.dylib`, exactly as the shipped
library was. `build_osx/lib/mujoco_plugin/librobosim_hydrodynamics.dylib` is installed next to them.
The `.meta` files stay as they are.

One MuJoCo image. The framework build gives the library the install name
`@rpath/mujoco.framework/Versions/A/libmujoco.4.0.1.dylib`, the same as the shipped one. The plugin
depends on MuJoCo by that name only and has no `LC_RPATH` (`otool -L`, `otool -l`). The Unity package
loads `mujoco.dylib` first. When the plugin loads, dyld matches the plugin's dependency to the install
name of the image the process has already loaded, and binds it to that image. It does not open
`libmujoco.4.0.1.dylib`. `lsof -p <Editor pid>` shows `Plugins/Osx/mujoco.dylib` and
`Plugins/Osx/librobosim_hydrodynamics.dylib` mapped, and no other MuJoCo library (see Tested).

The fork's headers say 4.0.0. The plugin uses only calls and structs that are the same in both, plus the
two additions of fork change 15.

Linux x86_64, cross-built on macOS with LLVM (`L=/opt/homebrew/opt/llvm/bin`, plus `ld.lld`). Run these
from the repository root (`MJ=mujoco`, `P=RoboSim/Assets/Plugins`, `S=mujoco/plugin/hydrodynamics`).
`shim/` holds two empty files, `stdlib.h` and `math.h`: the plugin uses no C library function, and the
build is freestanding. The libraries now in `Plugins/Linux` and `Plugins/Windows` were built from the
plugin's sources before it had `passive_dvel`, against the shipped 4.0.1: they do not import
`mjd_addBodyVelDeriv` and add no derivative to `qDeriv`. They still have to be rebuilt from the current
sources against the fork's MuJoCo, linking the fork's `libmujoco.so` and `mujoco.lib` instead of the
shipped ones (with `--no-undefined`, linking the shipped `libmujoco.so.4.0.1` now fails on
`mjd_addBodyVelDeriv`).

```
for f in hydrodynamics hydro_world hydro_flex hydro_surfaces register; do
  $L/clang --target=x86_64-linux-gnu -ffreestanding -fPIC -O2 -std=c11 -fvisibility=hidden \
    -fno-stack-protector -fno-plt -Wall -Wextra -isystem shim -I $MJ/include -I $S -c $S/$f.c -o $f.o
done
ld.lld -shared -soname librobosim_hydrodynamics.so --hash-style=gnu -z noexecstack -z relro -z now \
  --no-undefined hydrodynamics.o hydro_world.o hydro_flex.o hydro_surfaces.o register.o $P/Linux/libmujoco.so.4.0.1 \
  -o $P/Linux/librobosim_hydrodynamics.so
```

On a Linux machine a normal toolchain should work too (not run): `gcc -shared -fPIC -O2 -std=c11 -fvisibility=hidden -I $MJ/include
-I $S $S/hydrodynamics.c $S/hydro_world.c $S/hydro_flex.c $S/hydro_surfaces.c $S/register.c -L <dir of libmujoco.so> -lmujoco -o librobosim_hydrodynamics.so`.
The library has `libmujoco.so.4.0.1` as its only dependency, which the loader finds by name among the
libraries the process already loaded.

Windows x64, cross-built on macOS with LLVM. The import library `mujoco.lib` is made from the exports
of the shipped `mujoco.dll`; the build has no C runtime (`HYDRO_NO_CRT` makes `register.c` provide
`DllMain` and `_fltused`).

```
$L/llvm-readobj --coff-exports $P/Windows/mujoco/bin/mujoco.dll | sed -n 's/^ *Name: //p' > names.txt
(echo "LIBRARY mujoco.dll"; echo "EXPORTS"; cat names.txt) > mujoco.def
$L/llvm-dlltool -m i386:x86-64 -d mujoco.def -l mujoco.lib
for f in hydrodynamics hydro_world hydro_flex hydro_surfaces register; do
  $L/clang --target=x86_64-pc-windows-msvc -ffreestanding -DHYDRO_NO_CRT -O2 -std=c11 \
    -fno-stack-protector -Wall -Wextra -isystem shim -I $MJ/include -I $S -c $S/$f.c -o $f.obj
done
lld-link /dll /nodefaultlib /machine:x64 /entry:DllMain /subsystem:windows /nologo /opt:ref /opt:icf \
  /out:$P/Windows/mujoco/bin/robosim_hydrodynamics.dll hydrodynamics.obj hydro_world.obj hydro_flex.obj hydro_surfaces.obj register.obj mujoco.lib
```

With Visual Studio the usual build should work (not run), without `HYDRO_NO_CRT`: `cl /LD /O2 /std:c11 /I %MJ%\include /I %S% %S%\hydrodynamics.c %S%\hydro_world.c %S%\hydro_flex.c %S%\hydro_surfaces.c %S%\register.c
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
the project (`HydrodynamicsPluginTests`). The terminal speed is the drag law's with and without the
velocity derivative (see Velocity derivative, below).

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

Waves, macOS arm64, the same harness (time step 0.002 s):

- Calm water, bit for bit against the library installed before: a world instance (surface 0.3 m, current
  0.2 -0.1 0.05 m/s) and seven tilted, partly submerged, moving bodies (a box, a sphere, an ellipsoid, a
  capsule, a cylinder with a sphere in the same body, a mesh octahedron, and a box with an instance of
  its own that sets every attribute). Over 1000 steps `qfrc_passive`, `qpos` and `qvel` are
  bit-identical without the wave attributes, with blank ones (`" "` and `""`), with two waves in a zone
  far from every body (on the world instance only, and on both instances), and with a second zone that
  covers every body but that no wave names. The same waves named in that covering zone do change them.
- The three PlayMode wave tests, replayed: the small cube on the 10 m wave of 0.1 m misses the surface
  less its calm draft by at most 0.76 mm (the test's bound is 5 mm); the neutral sphere 1 m deep sways
  by 0.018345 m against `a e^(-k) = 0.018394 m` (-0.27 %) and drifts at 0.00097 m/s (the Stokes drift
  `a^2 omega k e^(-2k)` is 0.00106 m/s); in the zone beside the bodies the light cube moves by 1.4e-17 m
  in calm water and by 0.153 m in the wave.
- A body with an instance of its own (volume 0.008 m^3, height 0.2 m, heave damping 60 N s/m) on a wave
  of 0.1 m and 10 m: its heave follows the surface less its draft within 4.8 % of the amplitude, and it
  sways between -0.07 and 0.14 m along the wave (the water's orbit is +-0.1 m, plus the drift and the
  start). In calm water it stays at its waterline.
- The tilted clip against a Monte Carlo sum of 3e6 points per pose, 60 poses, slopes up to 0.6 (as a
  share of the geom's volume, and of its bounding radius for the centroid):

  | shape | volume error, max (mean) | centroid error, max |
  | --- | --- | --- |
  | sphere | 0.118 % (0.033 %) | 0.44 % |
  | ellipsoid | 0.116 % | 0.18 % |
  | box | 0.051 % | 0.12 % |
  | mesh | 0.365 % | 0.26 % |
  | cylinder | 0.199 % | 1.55 % |
  | capsule | 0.210 % | 0.37 % |

  These are within the Monte Carlo noise and the polyhedra's own error. Against the level clip of the
  same geom turned into the plane's frame: at most 4.5e-16 of the volume and 1.9e-15 of the radius.
- Every malformed config of the list under Waves fails with its warning, on a world instance and on an
  instance of a body: among them an amplitude of -0.1, a wavenumber and a frequency of 0 and below, and
  the directions (1.000002, 0), (2, 0), (0, 0) and (0.5, 0.5) of a second wave. Accepted: the numbers as
  the Unity project writes them, an upper-case exponent, tabs and line breaks, zones without waves (calm
  water), an amplitude of 0, and the directions (0.6, 0.8), (0.70710677, 0.70710677) (rounded to single
  precision) and (1.0000009, 0). These checks leave every valid config bit for bit as before.
- The math functions, under Waves.

The three wave tests of `HydrodynamicsPluginTests` fail with the library installed before
(`unrecognized attribute 'plugin:wave_zones' for plugin robosim.hydrodynamics`), and the seven other
tests pass with it. With the library of this folder installed in `Assets/Plugins/Osx` (macOS arm64,
after a restart of the Editor) all ten pass.

Velocity derivative (fork change 15), macOS arm64:

- **`qDeriv` against a finite difference.** `test/plugin/hydrodynamics/hydrodynamics_test.cc`, built
  with MuJoCo's CMake and run with `ctest -R HydrodynamicsDerivativeTest` in the build folder. Four
  models:
  - a free hull with an instance of its own: a current, waves, every damping and added-mass term, and
    the body frame, the inertial frame and the geom frame apart;
  - a chain of three hinges with an instance of its own on each link;
  - four free bodies at the surface of a world instance with a current and waves: a box, a capsule, a
    cylinder, and a body of a box and an ellipsoid;
  - a chain of three hinges at that surface.

  From a moving start, with `implicit`, for a dense and a sparse Jacobian, every 20 steps three times,
  each entry of `qDeriv` from `mjd_passive_vel` is within 1e-6 relative (1e-9 absolute) of the centred
  finite difference of `qfrc_passive` over `qvel` (`eps = 1e-6`). All four pass. Without
  `passive_dvel` all four fail, with 1152 entries off. They also fail when the derivative is wrong:
  with the sign of the Kutta lift flipped, both world tests fail; without the lever from the geom to
  the centre of mass, the free shapes fail; with `r = 0` in `hydroComDerivative`, the free hull fails.
- **The forces are those of before.** The harness, built against the fork's `mujoco.framework`, steps
  four scenes for 1500 steps with Euler: an instance of a body's own and a world instance, each in calm
  water and in waves. It prints `qfrc_passive` every step and the final `qpos` in hex. With this library
  and with the library installed before, the 6012 lines are identical. In both, the body's own
  instance in waves hits MuJoCo's instability check at 0.126 s. In the harness runs below, "before" is
  a build of the same sources without `passive_dvel`; its 6012 lines are the same too.
- **The light plate.** The 0.2 x 0.2 x 0.002 m plate of 40 g with an instance of its own (volume and
  height of the plate, linear damping 50 50 50 0.5 0.5 0.5): `h c / m = 2.5` in heave and 7.5 in roll
  and pitch at `h = 0.002 s`. It is released 0.05 m deep, spinning at 1 rad/s about x, for 15 s.
  - The library before, with every integrator, and this library with Euler: MuJoCo's instability check
    fires at the second step.
  - This library with `implicit` and `implicitfast`: finite. Over the last 5 s the plate is at its
    waterline within 3e-18 m, and its speed at the end is 1.2e-19 m/s. The largest angular speed is
    0.118 rad/s.
  - Its tilt stays at 2.67e-4 rad, which is the spin's `omega_0 I / c`. With the centre of buoyancy at
    the centre of mass, nothing rights it.
- **Welded plates.** Three such plates welded side by side, each with an instance of its own, gravity
  0, spinning at 1 rad/s: the library before diverges at the second step. This library with `implicit`
  and `implicitfast` stays finite, and the plates stop with a tilt of 2.67e-4. Three welded plates of
  13.3 g sharing one instance: the library before diverges at the first step; this one stops them with
  a tilt of 8.89e-5.
- **A world-mode plate.** The plate of 500 kg/m^3 above, released 0.3 m deep spinning at 1 rad/s,
  `implicit`, 15 s: finite with both libraries. Over the last 5 s, -1.2e-9 m from the waterline before
  and -8.6e-9 m now; at the end 6.0e-4 and 7.0e-4 m/s, 2.4e-3 and 5.5e-3 rad/s, tilts of 1.2e-5 and
  6.6e-6.
- **Terminal speed.** A box of 7.8125 kg with an instance of its own (linear damping 5, quadratic 15 in
  surge, a current of 0.3 -0.2 0.1 m/s), pushed by an actuator force of 20 N, gravity 0: after 4000
  steps it moves at 1.300000000000 m/s with Euler, RK4, `implicit` and `implicitfast`, with both
  libraries. The drag law gives 1.3 m/s.
- **A 20-link chain.** A free cube and 19 cubes on hinges (0.1 m, 1100 kg/m^3), with alternating axes,
  sinking through a current of 0.1 0.2 0 m/s in a world instance, 10 s. The largest hinge angle:

  | integrator | library before | this library | MuJoCo's `fluidshape="ellipsoid"` |
  | --- | --- | --- | --- |
  | Euler | 3.99e-13 rad | 3.99e-13 rad | 1.88e-13 rad |
  | `implicit` | 4.01e-13 rad | 4.12e-13 rad | 1.55e-13 rad |
  | `implicitfast` | 3.99e-13 rad | 7.99e-4 rad | 1.12e-3 rad |

  With `implicitfast`, the derivative is symmetrised (see Velocity derivative), and the chain bends by
  about as much as with MuJoCo's own fluid model. The same chain floating at the surface stays below
  1.6e-14 rad in every case.
- **Hinged thin plates.** 20 plates of 0.1 x 0.1 x 0.002 m, 1200 kg/m^3, hinged at their edges about
  y and z in turn, in the same current: the largest angle is 0.311744 rad with Euler with both
  libraries, 0.311546 and 0.311508 with `implicit`, and 0.311744 and 0.309641 with `implicitfast`.
- **PlayMode, with the library installed before:** 11 of the 14 tests pass. These three fail with
  `BADQACC: NaN/inf in qacc`, which `MjScene` raises from MuJoCo's instability check:
  - `ALightPlateWithAStrongDragOfItsOwnStaysFiniteAndSettlesAtTheSceneTimestep` (the plate above);
  - `AThinLightPlateSpinningFastInTheWorldWaterStaysFiniteAndSettlesAtTheSceneTimestep`;
  - `ThreeWeldedLightPlatesWithStrongDragsOfTheirOwnStayTogetherAndComeToRest`.

  `ATwentyLinkChainSinkingThroughACurrentInTheWorldWaterStaysStraight` passes, with a largest hinge
  angle of 6.06e-13 rad over 20 s.
- **PlayMode, with this library** and the fork's MuJoCo in `Assets/Plugins/Osx`, after a restart of
  the Editor: all 14 pass.
  - The world-mode plate spins at 25.6461 rad/s after the first step. Over the last 5 s it is 8.07e-10 m
    from its waterline; at the end it has 0.000295 m/s, 0.00232 rad/s and a tilt (sin) of 5.36e-6.
  - The chain's largest hinge angle is 0.000802 rad (the test's bound is 1e-2); its first link sinks
    from -1 m to -10.7909 m.
  - `AConstantActuatorForceReachesTheTerminalSpeedOfTheDampingLaw` passes unchanged (1.3 within 1e-6).
  - The 111 tests of the Physics category all pass.
- **One MuJoCo image.** The fork's framework build has the install name of the shipped library,
  `@rpath/mujoco.framework/Versions/A/libmujoco.4.0.1.dylib`. The plugin names only that install name
  and has no `LC_RPATH`, so the dynamic loader binds it to the `mujoco.dylib` that Unity has already
  loaded. In the running Editor, `lsof` lists only `Plugins/Osx/mujoco.dylib` and
  `Plugins/Osx/librobosim_hydrodynamics.dylib` among the MuJoCo images.

Ropes, macOS arm64, MuJoCo 4.0.1 (fork build) under `implicitfast`, time step 0.002 s:

- `hydrodynamics_test` (ctest, the plugin library of this folder): the three rope tests pass with the
  four older ones, 7 of 7. A rope hanging from a moving body, with a wave: the finite-difference
  velocity derivative equals the analytic one that the plugin writes. A rope tilted across the surface:
  the summed vertical force is `rho g pi r^2 L_sub` of the submerged length, within 1e-9 relative.
  A rope moving at 1 m/s across still water, gravity 0: the summed force is
  `-0.5 rho (pi/4)(2 r L)` (u = 1 m/s), within 1e-9 relative. The three tests fail with the library of the commit before (it applies no force to a rope)
  and the four older ones pass with it.
- A 10 m rope (21 points, radius 0.01 m, 5 kg, `<edge equality="true"/>`, first point pinned) that
  starts horizontal 1 m above the surface, pinned to a fixed body: after 40 s it hangs straight down,
  the tip at z = -9.02 m, all values finite, the largest speed 0.024 m/s and the largest edge strain
  0.64 %. The same rope without the plugin is still swinging after 40 s (tip at x = 8.23, z = -4.48,
  speed 1.75 m/s, largest edge strain 44.8 %).
- The same rope pinned to a free box (20 kg, 0.2 m) that falls from 2 m above the surface to a floor 14 m
  below it: the box is under the surface at 0.64 s with and without the plugin, and reaches the floor
  after 9.36 s with the plugin and after 1.80 s without it.

Water bodies (fork change 19), macOS arm64, MuJoCo 4.0.1 (fork build): the 10 tests of
`hydrodynamics_surfaces_test` and 2 cases added to `hydrodynamics_test` (ctest, the plugin library of this
folder); with the 7 older tests of `hydrodynamics_test`, which pass unchanged, 19 of 19. Two bodies of water (0.1 m and 0.4 m) and a dry column on an 8 x 4 grid of 0.5 m:
a box at each level floats with `rho g A depth` within 1e-9 relative; a box fully under the higher level and
one over the lower level get `rho g V` and 0; a box on dry ground and a box off the grid at each side get
exactly 0 force while moving (no drag either); a box whose centre is in a body and whose end reaches 0.25 m
over dry ground gets the buoyancy of its whole 0.6 m, and one whose centre is on dry ground and whose end
reaches 0.3 m over water gets 0; spheres centred on the edge between two cells are in the cell with the larger
coordinates (the dry one: 0; the 0.4 m one: `rho g` half a sphere), a sphere on the first and on the far edge of
the grid is in the first and the last cell, and one 0.0001 m beyond is off the grid. A body's own instance floats
at half its volume where the surface is at its centre of buoyancy, at its full volume 0.3 m under the surface,
and not at all on dry ground, with the same damping force on all. A rope of 1 m, 0.5 m under the surface,
half over a body: `rho g pi r^2` times 0.5 m, within 1e-9 relative; a rope at 0.3 m over the 0.4 m body is
under its surface. One body over the whole grid gives the same `qfrc_passive` as `surface`, bit for bit, in world
mode and for a body's own instance, with a current and waves. The finite-difference check of the velocity
derivative (the one of Velocity derivative) passes with two bodies at different levels, one body whose geoms
are in the two of them, and for the hanging rope. Ten malformed lists are refused with the warning that names
the fault. With the geoms cut at the instance's `surface` instead of the body's level, 4 of the 10 tests of
`hydrodynamics_surfaces_test` fail.

## Not verified

- The Bazel build: `test/plugin/hydrodynamics/BUILD.bazel` follows the other tests but was not built;
  no Bazel was available. The CMake build and its test ran (see Tested).
- Bodies that sleep: `passive_dvel` does not skip them, and no scene with sleeping bodies was run.
- RK4 ran only on the terminal-speed box of the harness. It does not read `qDeriv`.
- The x86_64 slices of the fork's macOS MuJoCo and of the plugin are built, and the plugin's imports
  there are MuJoCo's and the same system symbols as on arm64, but neither slice has been run.
- The libraries in `Plugins/Linux` and `Plugins/Windows` predate `passive_dvel` (see Build) and were
  not rebuilt. Neither those nor a rebuild have been run: there was no Linux or Windows machine. That
  holds for the waves too; their `sin` and `cos` there are those of the C libraries of those MuJoCo
  builds, which were not measured.
- Whether the bend that `implicitfast` gives the 20-link chain (see Tested) matters for the project's
  robots was not studied.
- The per-body path of world mode's library was compared with itself only: a body with an instance of
  its own is bit-identical with and without a world instance (new library on both sides), and the
  harness shows the per-body numbers above; there is no run of the previous library against this one
  on the same per-body model.
- Water bodies: the library with `surfaces` was built and run on macOS arm64 only (the libraries in
  `Plugins/Linux` and `Plugins/Windows` have no `surfaces`, and MuJoCo rejects an attribute that a plugin does
  not list). No scene with more than two bodies of water, with waves over a body's level, or with a
  body on a terrain read from a real environment was run in this folder's tests. The decision by one point
  (the centre of a geom) was not compared with clipping the geom by the region of its body.
- Replacing the library needs a restart of the Unity Editor: the MuJoCo plugin registry refuses a
  second registration of the same name from a different library image, and the operating system keeps
  the first image loaded.
- The player library paths in `MjPluginLibraries` follow Unity's layout for native plugins and have not
  been tried in a built player.
- Ropes: the library of this folder has been built and run on macOS arm64 only. The libraries in
  `Assets/Plugins` were not rebuilt for them, so the Unity Editor and the player do not apply water to
  a rope until they are. The drag of a rope is the ellipsoid model with MuJoCo's default coefficients;
  it was not compared with a measured rope or a towed cable, and the rest volume and the cut that
  neglects the radius were not compared with a mesh intersection. A rope that is not pinned and is in
  contact with a geom, or that crosses a wave zone's edge, was not run.
