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

// Tests for the robosim.hydrodynamics plugin: the velocity derivative that its passive_dvel adds to
// qDeriv (fork change 15) equals a centred finite difference of qfrc_passive over qvel, for a body's
// own instance and for the world instance. These tests guard the plugin's implicit water drag across
// MuJoCo updates: they fail when the plugin stops adding its derivative, or when the derivative no
// longer matches the forces of compute.
//
// Water bodies (fork change 19): with the attribute `surfaces` the same derivative matches the finite difference
// where two bodies of water at different levels hold the geoms, and for a rope. The tests of the bodies of water
// themselves are in hydrodynamics_surfaces_test.cc.
//
// Ropes (fork change 17): the world instance acts on a flexcomp dim="1", which has no geoms. Its
// derivative is checked the same way, hanging from a body that moves and turns; its buoyancy on a rope
// that crosses the surface equals rho g pi r^2 times the submerged length; its drag across the flow is
// the drag of the inscribed ellipsoid of MuJoCo's model. These tests fail when the plugin stops acting
// on the rope's vertex bodies, which is what the plugin did before the change.

#include <cmath>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>
#include "src/engine/engine_derivative.h"
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::std::string;
using ::std::vector;
using ::testing::NotNull;
using HydrodynamicsDerivativeTest = MujocoTest;

// errors smaller than this are ignored
static const mjtNum absolute_tolerance = MjTol(1e-9, 1e-3);

// corrected relative error
static mjtNum RelativeError(mjtNum a, mjtNum b) {
  mjtNum nominator = mjMAX(0, mju_abs(a - b) - absolute_tolerance);
  mjtNum denominator = (mju_abs(a) + mju_abs(b) + absolute_tolerance);
  return nominator / denominator;
}

// expect two dense nv x nv matrices to have elementwise relative error smaller than eps
static void ExpectMatrixNear(const vector<mjtNum>& actual, const vector<mjtNum>& expected, int nv,
                             mjtNum eps) {
  for (int i = 0; i < nv; i++) {
    for (int j = 0; j < nv; j++) {
      EXPECT_LT(RelativeError(actual[i * nv + j], expected[i * nv + j]), eps)
          << "error at position (" << i << ", " << j << ")"
          << "\nexpected = " << expected[i * nv + j]
          << "\nactual   = " << actual[i * nv + j];
    }
  }
}

// two wave components in one square zone around the origin (zone a k omega dx dy phase; deep water,
// omega^2 = g k), low enough that every geom at the mean surface stays in the water
static const char* const kWaves =
    R"(<config key="waves" value="0 0.02 2 4.4294469 1 0 0.3  0 0.01 3 5.4249424 0.6 0.8 1.1"/>
        <config key="wave_zones"
                value="1 1 4 -20 -20 20 -20 20 20 -20 20
                       4 -20 -20 20 -20 20 -20 20 20 20 20 -20 20 -20 20 -20 -20"/>)";

// two bodies of water over the grid of 6 x 4 cells of 1 m (x from -1 to 5, y from -2 to 2): one at 0.08 m over
// the columns 0 to 3 (x from -1 to 3), the other at 0.12 m over the columns 4 and 5 (x from 3 to 5). The bodies
// of kWorldFreeBodies stand at x = 0, 1, 2 and 3 m: the first three are in the first body of water, and the
// compound body, which stands on the edge, has its ellipsoid (x = 2.94) in the first and its box (x = 3.05) in
// the second.
static const char* const kWaterBodies =
    R"(<config key="surfaces" value="-1 -2 1 6 4
                                     0.08 4  0 0 4  1 0 4  2 0 4  3 0 4
                                     0.12 4  0 4 2  1 4 2  2 4 2  3 4 2"/>)";

// a body's own instance: damping, added mass, buoyancy, a current and waves; the body frame, the
// inertial frame and the geom frame all differ
static string OwnInstanceModel(const string& bodies) {
  return R"(
<mujoco>
  <extension>
    <plugin plugin="robosim.hydrodynamics">
      <instance name="hull_water">
        <config key="density" value="1025"/>
        <config key="surface" value="0"/>
        <config key="current" value="0.3 -0.2 0.05"/>
        )" + string(kWaves) + R"(
        <config key="volume" value="0.008"/>
        <config key="buoyancy_center" value="0.01 0 -0.02"/>
        <config key="height" value="0.2"/>
        <config key="linear_damping" value="13 7 33 0.4 0.6 0.5"/>
        <config key="quadratic_damping" value="141 217 190 1.2 0.7 1.5"/>
        <config key="added_mass" value="5.5 12.7 14.6 0.12 0.15 0.11"/>
      </instance>
    </plugin>
  </extension>
  <worldbody>)" + bodies + R"(
  </worldbody>
</mujoco>
)";
}

// the world instance: a current and waves, the bodies partly submerged
static string WorldModel(const string& bodies) {
  return R"(
<mujoco>
  <extension>
    <plugin plugin="robosim.hydrodynamics">
      <instance name="water">
        <config key="density" value="1000"/>
        <config key="surface" value="0.1"/>
        <config key="current" value="0.2 0.1 -0.03"/>
        )" + string(kWaves) + R"(
      </instance>
    </plugin>
  </extension>
  <worldbody>)" + bodies + R"(
  </worldbody>
</mujoco>
)";
}

// the world instance with two bodies of water instead of the one flat surface, and the same current and waves
static string WorldModelWithWaterBodies(const string& bodies) {
  return R"(
<mujoco>
  <extension>
    <plugin plugin="robosim.hydrodynamics">
      <instance name="water">
        <config key="density" value="1000"/>
        <config key="current" value="0.2 0.1 -0.03"/>
        )" + string(kWaves) + string(kWaterBodies) + R"(
      </instance>
    </plugin>
  </extension>
  <worldbody>)" + bodies + R"(
  </worldbody>
</mujoco>
)";
}

static const char* const kOwnFreeBody = R"(
    <body name="hull" pos="0.2 -0.1 -0.02" euler="5 -10 20">
      <freejoint/>
      <geom type="box" size="0.2 0.1 0.1" mass="11.5" pos="0.03 0.01 -0.02" euler="0 0 15"/>
      <plugin instance="hull_water"/>
    </body>)";

static const char* const kOwnChain = R"(
    <body name="link1" pos="1 0 0.05">
      <joint type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.03" fromto="0 0 0 0.3 0 -0.1" mass="1"/>
      <plugin instance="hull_water"/>
      <body name="link2" pos="0.3 0 -0.1">
        <joint type="hinge" axis="0 0 1"/>
        <geom type="box" size="0.12 0.03 0.02" pos="0.12 0 0" mass="0.8"/>
        <plugin instance="hull_water"/>
        <body name="link3" pos="0.24 0 0">
          <joint type="hinge" axis="1 0 1"/>
          <geom type="cylinder" size="0.03 0.1" pos="0.1 0 0" euler="0 90 0" mass="0.6"/>
          <plugin instance="hull_water"/>
        </body>
      </body>
    </body>)";

// a box, a capsule (the slender shape), a cylinder and a body of two geoms, each free and at the
// surface
static const char* const kWorldFreeBodies = R"(
    <body name="box" pos="0 0 0.1" euler="10 20 30">
      <freejoint/>
      <geom type="box" size="0.1 0.06 0.04" density="600"/>
    </body>
    <body name="capsule" pos="1 0 0.1" euler="40 10 0">
      <freejoint/>
      <geom type="capsule" size="0.03 0.15" density="500"/>
    </body>
    <body name="cylinder" pos="2 0 0.1" euler="0 70 10">
      <freejoint/>
      <geom type="cylinder" size="0.05 0.1" density="700"/>
    </body>
    <body name="compound" pos="3 0 0.1" euler="20 -30 5">
      <freejoint/>
      <geom type="box" size="0.08 0.05 0.03" pos="0.05 0 0" density="500"/>
      <geom type="ellipsoid" size="0.06 0.04 0.03" pos="-0.06 0.02 0.01" euler="0 30 0"
            density="900"/>
    </body>)";

static const char* const kWorldChain = R"(
    <body name="link1" pos="4 0 0.1">
      <joint type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.04" fromto="0 0 0 0.3 0 0" density="600"/>
      <body name="link2" pos="0.3 0 0">
        <joint type="hinge" axis="0 0 1"/>
        <geom type="box" size="0.12 0.05 0.04" pos="0.12 0 0" density="600"/>
        <body name="link3" pos="0.24 0 0">
          <joint type="hinge" axis="1 0 1"/>
          <geom type="cylinder" size="0.05 0.1" pos="0.1 0 0" euler="0 90 0" density="600"/>
        </body>
      </body>
    </body>)";

// d qfrc_passive / d qvel from mjd_passive_vel, as a dense nv x nv matrix
static vector<mjtNum> AnalyticDvel(const mjModel* m, mjData* d) {
  int nv = m->nv;
  mju_zero(d->qDeriv, m->nD);
  mjd_passive_vel(m, d);
  vector<mjtNum> dense(nv * nv);
  mju_sparse2dense(dense.data(), d->qDeriv, nv, nv, m->D_rownnz, m->D_rowadr, m->D_colind);
  return dense;
}

// centred finite difference of qfrc_passive with respect to qvel, dense nv x nv
static vector<mjtNum> FiniteDifferenceDvel(const mjModel* m, mjData* d, mjtNum eps) {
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

// every geom crosses the mean surface (its bounding sphere does), so the submerged fraction is
// neither 0 nor 1
static void ExpectAtSurface(const mjModel* m, const mjData* d, mjtNum surface) {
  for (int g = 0; g < m->ngeom; g++) {
    EXPECT_LT(mju_abs(d->geom_xpos[3 * g + 2] - surface), m->geom_rbound[g])
        << "geom " << g << " is not at the surface";
  }
}

// From a moving start, steps the model with the implicit integrator and compares, at several states
// on the way, the derivative in qDeriv with the finite difference of qfrc_passive, for a dense and a
// sparse Jacobian. For the world instance, `surface` is the mean surface height that every geom
// crosses; a body's own instance does not use the geoms (nullptr).
static void ExpectDerivativeMatchesFiniteDifference(const string& xml, const mjtNum* surface) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  mjModel* m = model.get();
  ASSERT_EQ(m->nplugin, 1);
  MjDataPtr data = MakeData(model);
  mjData* d = data.get();
  int nv = m->nv;

  // implicit: qDeriv is used as it is, not symmetrised
  m->opt.integrator = mjINT_IMPLICIT;
  for (mjtJacobian sparsity : {mjJAC_DENSE, mjJAC_SPARSE}) {
    m->opt.jacobian = sparsity;
    mj_resetData(m, d);
    for (int i = 0; i < nv; i++) d->qvel[i] = 0.8 * std::sin(1.7 * i + 0.4);
    mj_forward(m, d);

    for (int check = 0; check < 3; check++) {
      for (int step = 0; step < 20; step++) mj_step(m, d);
      mj_forward(m, d);
      if (surface) ExpectAtSurface(m, d, *surface);

      // the bodies still move
      EXPECT_GT(mju_norm(d->qvel, nv), 0.1);

      vector<mjtNum> analytic = AnalyticDvel(m, d);
      vector<mjtNum> fd = FiniteDifferenceDvel(m, d, MjEps(1e-6, 1e-4));

      // the water forces depend on velocity
      EXPECT_GT(mju_norm(fd.data(), nv * nv), 1);

      ExpectMatrixNear(analytic, fd, nv, MjTol(1e-6, 1e-2));
    }
  }
}

TEST_F(HydrodynamicsDerivativeTest, OwnInstanceOnFreeBody) {
  ExpectDerivativeMatchesFiniteDifference(OwnInstanceModel(kOwnFreeBody), nullptr);
}

TEST_F(HydrodynamicsDerivativeTest, OwnInstanceOnHingedChain) {
  ExpectDerivativeMatchesFiniteDifference(OwnInstanceModel(kOwnChain), nullptr);
}

TEST_F(HydrodynamicsDerivativeTest, WorldInstanceOnPartlySubmergedShapes) {
  const mjtNum surface = 0.1;
  ExpectDerivativeMatchesFiniteDifference(WorldModel(kWorldFreeBodies), &surface);
}

// every geom crosses the surface of its own body of water; the compound body has a geom in each of the two
TEST_F(HydrodynamicsDerivativeTest, WorldInstanceWithWaterBodiesOnPartlySubmergedShapes) {
  const mjtNum surface = 0.1;  // a level that every geom crosses, whatever its body of water
  ExpectDerivativeMatchesFiniteDifference(WorldModelWithWaterBodies(kWorldFreeBodies), &surface);
}

TEST_F(HydrodynamicsDerivativeTest, WorldInstanceOnHingedChain) {
  const mjtNum surface = 0.1;
  ExpectDerivativeMatchesFiniteDifference(WorldModel(kWorldChain), &surface);
}

// a rope of 1 m (11 vertices, 10 edges of 0.1 m, radius 1 cm) that hangs from a free body whose first
// vertex is pinned to it, mostly under the water surface at 0.1 m; the edges keep its length
static const char* const kHangingRope = R"(
    <body name="hook" pos="0 0 0.3" euler="10 20 30">
      <freejoint/>
      <geom type="sphere" size="0.05" density="500"/>
      <flexcomp name="rope" type="grid" dim="1" count="11 1 1" spacing="0.1 1 1" pos="0 0 -0.5"
                euler="0 90 0" radius="0.01" mass="0.3">
        <edge equality="true"/>
        <pin id="0"/>
        <contact selfcollide="none"/>
      </flexcomp>
    </body>)";

// the world instance with calm water at 0.1 m and the options of the model; no current, no waves
static string CalmModel(const string& options, const string& bodies) {
  return R"(
<mujoco>
  )" + options + R"(
  <extension>
    <plugin plugin="robosim.hydrodynamics">
      <instance name="water">
        <config key="density" value="1000"/>
        <config key="surface" value="0.1"/>
      </instance>
    </plugin>
  </extension>
  <worldbody>)" + bodies + R"(
  </worldbody>
</mujoco>
)";
}

// a free rope of 1 m (radius 1 cm), the tilted line that crosses the surface at its middle
static const char* const kFreeRope = R"(
    <flexcomp name="rope" type="grid" dim="1" count="11 1 1" spacing="0.1 1 1" pos="0 0 0.1"
              euler="0 40 0" radius="0.01" mass="0.3">
      <contact selfcollide="none"/>
    </flexcomp>)";

// the sum of the forces on the free vertices along z, from the slide joints along z
static mjtNum SumVerticalForce(const mjModel* m, const mjData* d) {
  mjtNum sum = 0;
  for (int j = 0; j < m->njnt; j++) {
    if (m->jnt_type[j] == mjJNT_SLIDE && mju_abs(m->jnt_axis[3 * j + 2]) > 0.5) {
      sum += m->jnt_axis[3 * j + 2] * d->qfrc_passive[m->jnt_dofadr[j]];
    }
  }
  return sum;
}

// the plugin's derivative on a rope pinned to a moving, turning body, with waves
TEST_F(HydrodynamicsDerivativeTest, WorldInstanceOnRopeHangingFromMovingBody) {
  ExpectDerivativeMatchesFiniteDifference(WorldModel(kHangingRope), nullptr);
}

// the rope of kHangingRope in the body of water at 0.08 m: the derivative is still the finite difference
TEST_F(HydrodynamicsDerivativeTest, WorldInstanceWithWaterBodiesOnRopeHangingFromMovingBody) {
  ExpectDerivativeMatchesFiniteDifference(WorldModelWithWaterBodies(kHangingRope), nullptr);
}

// buoyancy on a rope that crosses the surface: the force is the weight of the displaced water, and the
// displaced volume is the cross-section times the length of the rope under the surface
TEST_F(HydrodynamicsDerivativeTest, RopeBuoyancyIsTheWeightOfTheDisplacedWater) {
  char error[1024];
  MjModelPtr model = LoadModelFromString(CalmModel("", kFreeRope).c_str(), error, sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  const mjModel* m = model.get();
  MjDataPtr data = MakeData(model);
  mjData* d = data.get();
  mj_forward(m, d);

  // the length of the rope under the surface, edge by edge (each edge is a straight line)
  const mjtNum surface = 0.1, radius = 0.01;
  mjtNum submerged = 0;
  ASSERT_EQ(m->nflex, 1);
  for (int e = 0; e < m->flex_edgenum[0]; e++) {
    const mjtNum* a = d->flexvert_xpos + 3 * m->flex_edge[2 * (m->flex_edgeadr[0] + e)];
    const mjtNum* b = d->flexvert_xpos + 3 * m->flex_edge[2 * (m->flex_edgeadr[0] + e) + 1];
    const mjtNum below_a = surface - a[2], below_b = surface - b[2];
    const mjtNum length = mju_dist3(a, b);
    if (below_a >= 0 && below_b >= 0) {
      submerged += length;
    } else if (below_a > 0 || below_b > 0) {
      submerged += length * mju_max(below_a, below_b) / mju_abs(below_a - below_b);
    }
  }
  EXPECT_GT(submerged, 0.2);
  EXPECT_LT(submerged, 0.8);

  const mjtNum expected = 1000 * 9.81 * mjPI * radius * radius * submerged;
  EXPECT_NEAR(SumVerticalForce(m, d), expected, 1e-9 * expected);
}

// drag across the flow: a rope that moves at 1 m/s through still water, without gravity, is slowed by
// 0.5 rho Cd u^2 times the area of the inscribed ellipsoid of every element. MuJoCo's blunt coefficient
// 0.5 is a drag coefficient Cd of 1, and the area is pi/4 of the cylinder's (2 r L)
TEST_F(HydrodynamicsDerivativeTest, RopeDragAcrossTheFlowIsTheEllipsoidModelsDrag) {
  const string rope = R"(
    <flexcomp name="rope" type="grid" dim="1" count="11 1 1" spacing="0.1 1 1" pos="0 0 -1"
              radius="0.01" mass="0.3">
      <contact selfcollide="none"/>
    </flexcomp>)";
  char error[1024];
  MjModelPtr model = LoadModelFromString(CalmModel(R"(<option gravity="0 0 0"/>)", rope).c_str(), error,
                                         sizeof(error));
  ASSERT_THAT(model, NotNull()) << error;
  const mjModel* m = model.get();
  MjDataPtr data = MakeData(model);
  mjData* d = data.get();
  for (int j = 0; j < m->njnt; j++) {
    if (m->jnt_type[j] == mjJNT_SLIDE && mju_abs(m->jnt_axis[3 * j + 2]) > 0.5) {
      d->qvel[m->jnt_dofadr[j]] = m->jnt_axis[3 * j + 2];
    }
  }
  mj_forward(m, d);

  const mjtNum radius = 0.01, length = 1.0;
  const mjtNum expected = -0.5 * 1000 * 1.0 * 1.0 * (mjPI / 4) * (2 * radius * length);
  EXPECT_NEAR(SumVerticalForce(m, d), expected, 1e-9 * mju_abs(expected));
}

}  // namespace
}  // namespace mujoco
