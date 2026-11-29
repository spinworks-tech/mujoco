// Build smoke test for the robosim.hydrodynamics plugin.
//
// usage: hydro_smoke <plugin library> <model.xml>
//
// Loads the plugin library, loads the model, steps it 1000 times with the implicitfast integrator
// and exits non-zero if
//   - the plugin or the model does not load,
//   - the library and the header disagree on the MuJoCo version,
//   - the plugin has no passive_dvel callback,
//   - any qpos or qvel is not finite,
//   - qDeriv has only zero entries after a step (the plugin's derivative did not reach qDeriv).
//
// The model has no joint damping, no actuator and no MuJoCo fluid, so under implicitfast the only
// source of qDeriv entries is the plugin. mj_step leaves the qDeriv of its implicit step in mjData
// (mj_implicitSkip, engine_forward.c).

#include <math.h>
#include <stdio.h>

#include <mujoco/mujoco.h>

#define NSTEP 1000

static int fail(const char* what) {
  fprintf(stderr, "FAIL: %s\n", what);
  return 1;
}

int main(int argc, char** argv) {
  if (argc != 3) {
    fprintf(stderr, "usage: %s <plugin library> <model.xml>\n", argv[0]);
    return 2;
  }

  setvbuf(stdout, NULL, _IONBF, 0);
  printf("MuJoCo library %s, header %d\n", mj_versionString(), mjVERSION_HEADER);
  if (mj_version() != mjVERSION_HEADER) {
    return fail("library version differs from the header version");
  }

  // plugin
  mj_loadPluginLibrary(argv[1]);
  const mjpPlugin* plugin = mjp_getPlugin("robosim.hydrodynamics", NULL);
  if (!plugin) {
    return fail("plugin robosim.hydrodynamics is not registered after loading the library");
  }
  if (!plugin->passive_dvel) {
    return fail("plugin has no passive_dvel callback");
  }

  // model
  char error[1000] = "";
  mjModel* m = mj_loadXML(argv[2], NULL, error, sizeof(error));
  if (!m) {
    fprintf(stderr, "%s\n", error);
    return fail("model did not load");
  }
  mjData* d = mj_makeData(m);
  if (!d) {
    mj_deleteModel(m);
    return fail("mj_makeData failed");
  }
  m->opt.integrator = mjINT_IMPLICITFAST;

  // the box moves through the water
  d->qvel[0] = 0.5;
  d->qvel[2] = 0.3;

  int status = 0;
  mjtNum maxderiv = 0;
  for (int i = 0; i < NSTEP && !status; i++) {
    mj_step(m, d);

    for (int j = 0; j < m->nq; j++) {
      if (!isfinite(d->qpos[j])) {
        status = fail("qpos is not finite");
        break;
      }
    }
    for (int j = 0; j < m->nv; j++) {
      if (!isfinite(d->qvel[j])) {
        status = fail("qvel is not finite");
        break;
      }
    }

    // largest qDeriv entry of the last step
    for (int r = 0; r < m->nv; r++) {
      for (int k = 0; k < m->D_rownnz[r]; k++) {
        mjtNum v = fabs(d->qDeriv[m->D_rowadr[r] + k]);
        if (!isfinite(v)) {
          status = fail("qDeriv is not finite");
        } else if (v > maxderiv) {
          maxderiv = v;
        }
      }
    }
  }

  if (!status) {
    printf("%d steps: z = %g, max |qvel| = %g, max |qDeriv| = %g\n", NSTEP, d->qpos[2],
           mju_max(mju_max(fabs(d->qvel[0]), fabs(d->qvel[1])), fabs(d->qvel[2])), maxderiv);
    if (!(maxderiv > 0)) {
      status = fail("qDeriv is zero: the plugin's derivative did not reach qDeriv");
    }
  }

  mj_deleteData(d);
  mj_deleteModel(m);
  if (!status) {
    printf("PASS\n");
  }
  return status;
}
