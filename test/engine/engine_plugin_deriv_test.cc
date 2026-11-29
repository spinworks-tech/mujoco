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
// Tests for engine/engine_plugin_deriv.c.

#include "src/engine/engine_plugin_deriv.h"

#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_derivative.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::std::vector;
using ::testing::NotNull;
using PluginDerivTest = MujocoTest;

// errors smaller than this are ignored
static const mjtNum absolute_tolerance = MjTol(1e-9, 1e-3);

// corrected relative error
static mjtNum RelativeError(mjtNum a, mjtNum b) {
  mjtNum nominator = mjMAX(0, mju_abs(a - b) - absolute_tolerance);
  mjtNum denominator = (mju_abs(a) + mju_abs(b) + absolute_tolerance);
  return nominator / denominator;
}

// expect the square block [begin, end) of two dense nv x nv matrices to have
// elementwise relative error smaller than eps
static void ExpectBlockNear(const vector<mjtNum>& actual,
                            const vector<mjtNum>& expected, int nv, int begin,
                            int end, mjtNum eps) {
  for (int i = begin; i < end; i++) {
    for (int j = begin; j < end; j++) {
      EXPECT_LT(RelativeError(actual[i * nv + j], expected[i * nv + j]), eps)
          << "error at position (" << i << ", " << j << ")"
          << "\nexpected = " << expected[i * nv + j]
          << "\nactual   = " << actual[i * nv + j];
    }
  }
}

// largest |A(i,j) - A(j,i)| in the square block [begin, end) of a dense matrix
static mjtNum BlockAsymmetry(const vector<mjtNum>& mat, int nv, int begin,
                             int end) {
  mjtNum asymmetry = 0;
  for (int i = begin; i < end; i++) {
    for (int j = begin; j < end; j++) {
      asymmetry = mjMAX(asymmetry, mju_abs(mat[i * nv + j] - mat[j * nv + i]));
    }
  }
  return asymmetry;
}

// test wrench at the com, world frame: w = A*u + c*(u'*u)*u
//   u = [com velocity; angular velocity], w = [force; torque]
//   A: non-symmetric, couples linear and angular velocity
static const mjtNum kCoupling[36] = {
  -2.0,  0.3, -0.1,  0.4,  0.0,  0.2,
   0.5, -1.5,  0.2, -0.3,  0.6,  0.0,
  -0.2,  0.1, -1.0,  0.1, -0.2,  0.5,
   0.3, -0.4,  0.0, -0.8,  0.1, -0.2,
   0.1,  0.2, -0.5,  0.3, -0.6,  0.1,
  -0.4,  0.0,  0.3, -0.1,  0.2, -0.4,
};
static const mjtNum kCubic = -0.3;

// body that holds the plugin instance
static int PluginBody(const mjModel* m, int instance) {
  for (int b = 1; b < m->nbody; b++) {
    if (m->body_plugin[b] == instance) {
      return b;
    }
  }
  return -1;
}

// u = [com velocity; angular velocity] of body, world frame
static void BodyVelocity(const mjModel* m, const mjData* d, int body,
                         mjtNum u[6]) {
  mjtNum vel[6];
  mj_objectVelocity(m, d, mjOBJ_BODY, body, vel, /*flg_local=*/0);
  mju_copy3(u, vel + 3);
  mju_copy3(u + 3, vel);
}

// passive plugin that applies the test wrench to its body
static void RegisterVelocityWrenchPlugin() {
  mjpPlugin plugin;
  mjp_defaultPlugin(&plugin);

  plugin.name = "robowork.test.velocitywrench";
  plugin.capabilityflags |= mjPLUGIN_PASSIVE;

  plugin.nstate = +[](const mjModel* m, int instance) { return 0; };

  plugin.compute = +[](const mjModel* m, mjData* d, int instance, int type) {
    int body = PluginBody(m, instance);
    mjtNum u[6], w[6];
    BodyVelocity(m, d, body, u);
    mju_mulMatVec(w, kCoupling, u, 6, 6);
    mju_addToScl(w, u, kCubic * mju_dot(u, u, 6), 6);
    mj_applyFT(m, d, w, w + 3, d->xipos + 3 * body, body, d->qfrc_passive);
  };

  // D = dw/du = A + c*((u'*u)*I + 2*u*u')
  plugin.passive_dvel = +[](const mjModel* m, mjData* d, int instance) {
    int body = PluginBody(m, instance);
    mjtNum u[6], D[36];
    BodyVelocity(m, d, body, u);
    mjtNum uu = mju_dot(u, u, 6);
    for (int i = 0; i < 6; i++) {
      for (int j = 0; j < 6; j++) {
        D[i * 6 + j] = kCoupling[i * 6 + j] + kCubic * 2 * u[i] * u[j];
      }
      D[i * 6 + i] += kCubic * uu;
    }
    mjd_addBodyVelDeriv(m, d, body, D);
  };

  mjp_registerPlugin(&plugin);
}

// free body with a welded child, and a chain of three hinged links,
// every body has a plugin instance
static const char* const kModel = R"(
<mujoco>
  <extension>
    <plugin plugin="robowork.test.velocitywrench"/>
  </extension>
  <worldbody>
    <body name="free" pos="0 0 1">
      <freejoint/>
      <geom type="box" size=".1 .2 .3"/>
      <plugin plugin="robowork.test.velocitywrench"/>
      <body name="welded" pos=".3 .1 -.2">
        <geom type="sphere" size=".1"/>
        <plugin plugin="robowork.test.velocitywrench"/>
      </body>
    </body>
    <body name="link1" pos="1 0 0">
      <joint type="hinge" axis="0 1 0"/>
      <geom type="capsule" size=".05" fromto="0 0 0 .5 0 0"/>
      <plugin plugin="robowork.test.velocitywrench"/>
      <body name="link2" pos=".5 0 0">
        <joint type="hinge" axis="0 0 1"/>
        <geom type="capsule" size=".05" fromto="0 0 0 .4 .1 0"/>
        <plugin plugin="robowork.test.velocitywrench"/>
        <body name="link3" pos=".4 .1 0">
          <joint type="hinge" axis="1 0 1"/>
          <geom type="capsule" size=".05" fromto="0 0 0 .3 0 .2"/>
          <plugin plugin="robowork.test.velocitywrench"/>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>
)";

// dofs of the free body tree: [0, kNumFree), dofs of the chain: [kNumFree, nv)
static const int kNumFree = 6;

// rotated configuration, all dofs moving
static void SetState(const mjModel* m, mjData* d) {
  mj_resetData(m, d);
  const mjtNum qpos[10] = {.1, -.2, 1, .8, .3, -.4, .2, .4, -.7, 1.1};
  const mjtNum qvel[9] = {.3, -.5, .2, .7, -.4, .6, .8, -.6, 1.2};
  mju_copy(d->qpos, qpos, m->nq);
  mju_normalize4(d->qpos + 3);
  mju_copy(d->qvel, qvel, m->nv);
  mj_forward(m, d);
}

// d qfrc_passive / d qvel from mjd_passive_vel, as a dense nv x nv matrix
static vector<mjtNum> AnalyticDvel(const mjModel* m, mjData* d) {
  int nv = m->nv;
  mju_zero(d->qDeriv, m->nD);
  mjd_passive_vel(m, d);
  vector<mjtNum> dense(nv * nv);
  mju_sparse2dense(dense.data(), d->qDeriv, nv, nv, m->D_rownnz, m->D_rowadr,
                   m->D_colind);
  return dense;
}

// centered finite difference of qfrc_passive w.r.t qvel, dense nv x nv
static vector<mjtNum> FiniteDifferenceDvel(const mjModel* m, mjData* d,
                                           mjtNum eps) {
  int nv = m->nv;
  vector<mjtNum> dense(nv * nv);
  vector<mjtNum> plus(nv);
  for (int i = 0; i < nv; i++) {
    mjtNum qvel_i = d->qvel[i];
    d->qvel[i] = qvel_i + eps;
    mj_fwdVelocity(m, d);
    mju_copy(plus.data(), d->qfrc_passive, nv);
    d->qvel[i] = qvel_i - eps;
    mj_fwdVelocity(m, d);
    d->qvel[i] = qvel_i;
    for (int j = 0; j < nv; j++) {
      dense[j * nv + i] = (plus[j] - d->qfrc_passive[j]) / (2 * eps);
    }
  }
  mj_fwdVelocity(m, d);
  return dense;
}

// implicit: plugin derivative matches finite differences of qfrc_passive
TEST_F(PluginDerivTest, PassiveDvelMatchesFiniteDifference) {
  RegisterVelocityWrenchPlugin();
  char error[1024];
  MjModelPtr model = LoadModelFromString(kModel, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  mjModel* m = model.get();
  ASSERT_EQ(m->nv, kNumFree + 3);
  ASSERT_EQ(m->nplugin, 5);
  MjDataPtr data = MakeData(model);
  mjData* d = data.get();
  int nv = m->nv;

  m->opt.integrator = mjINT_IMPLICIT;
  for (mjtJacobian sparsity : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = sparsity;
    SetState(m, d);

    vector<mjtNum> analytic = AnalyticDvel(m, d);
    vector<mjtNum> fd = FiniteDifferenceDvel(m, d, MjEps(1e-6, 1e-4));

    // the plugin forces depend on velocity
    EXPECT_GT(mju_norm(fd.data(), nv * nv), 1);

    // whole matrix, including the zero blocks between the two trees
    ExpectBlockNear(analytic, fd, nv, 0, nv, MjTol(1e-6, 1e-2));
  }
}

// implicitfast: chain contribution is symmetrized, free body's is not
TEST_F(PluginDerivTest, PassiveDvelImplicitFastSymmetry) {
  RegisterVelocityWrenchPlugin();
  char error[1024];
  MjModelPtr model = LoadModelFromString(kModel, error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  mjModel* m = model.get();
  ASSERT_EQ(m->nv, kNumFree + 3);
  MjDataPtr data = MakeData(model);
  mjData* d = data.get();
  int nv = m->nv;

  for (mjtJacobian sparsity : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = sparsity;
    SetState(m, d);

    m->opt.integrator = mjINT_IMPLICIT;
    vector<mjtNum> full = AnalyticDvel(m, d);
    m->opt.integrator = mjINT_IMPLICITFAST;
    vector<mjtNum> fast = AnalyticDvel(m, d);

    // both blocks are non-symmetric under implicit
    EXPECT_GT(BlockAsymmetry(full, nv, 0, kNumFree), 0.01);
    EXPECT_GT(BlockAsymmetry(full, nv, kNumFree, nv), 0.01);

    // free body block: not symmetrized
    ExpectBlockNear(fast, full, nv, 0, kNumFree, MjTol(1e-12, 1e-5));

    // chain block: J'*sym(D)*J = sym(J'*D*J)
    vector<mjtNum> sym(nv * nv);
    mju_symmetrize(sym.data(), full.data(), nv);
    ExpectBlockNear(fast, sym, nv, kNumFree, nv, MjTol(1e-12, 1e-5));
  }
}

}  // namespace
}  // namespace mujoco
