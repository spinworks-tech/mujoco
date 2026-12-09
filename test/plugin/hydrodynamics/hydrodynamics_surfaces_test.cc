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

// Tests for the water bodies of the robosim.hydrodynamics plugin (fork change 19): the config attribute
// `surfaces` replaces the one flat water surface by several bodies of water, each a mean surface height and a
// region of cells of a grid.
//
// The model of the tests: a grid of 8 x 4 cells of 0.5 m, x from -1 to 3 and y from -1 to 1. One body of water
// at 0.1 m lies over the columns 0 to 3 (x from -1 to 1), the column 4 (x from 1 to 1.5) is dry ground, and a
// second body at 0.4 m lies over the columns 5 to 7 (x from 1.5 to 3).
//
// What the tests guard: a geom (a rope element, a body's centre of buoyancy) is in the body that holds its
// centre and gets that body's level; on dry ground or off the grid it gets no water forces; a geom that reaches
// over the edge of its body is not cut off, and one whose centre is on dry ground gets nothing; one body that
// covers everything is the flat surface of the same height, bit for bit; the plugin refuses malformed numbers.

#include <cmath>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::std::string;
using ::std::vector;
using ::testing::HasSubstr;
using ::testing::NotNull;
using HydrodynamicsSurfacesTest = MujocoTest;

static const mjtNum kGravity = 9.81;
static const mjtNum kDensity = 1000;

// the grid and its two bodies of water: the grid (x0 y0 cell columns rows), then per body level nRuns and per run
// row column count
static const char* const kSurfaces = R"(<config key="surfaces" value="
    -1 -1 0.5 8 4
    0.1 4   0 0 4  1 0 4  2 0 4  3 0 4
    0.4 4   0 5 3  1 5 3  2 5 3  3 5 3"/>)";

// the world instance, with the water config lines `water` and the bodies `bodies`
static string WorldModel(const string& water, const string& bodies, const string& options = "") {
  return R"(
<mujoco>
  )" + options + R"(
  <extension>
    <plugin plugin="robosim.hydrodynamics">
      <instance name="water">
        <config key="density" value="1000"/>
        )" + water + R"(
      </instance>
    </plugin>
  </extension>
  <worldbody>)" + bodies + R"(
  </worldbody>
</mujoco>
)";
}

// a free box of the half sizes `half` at `pos`
static string Box(const string& name, const string& pos, const string& half) {
  return "<body name=\"" + name + "\" pos=\"" + pos + "\"><freejoint/><geom type=\"box\" size=\"" + half +
         "\" mass=\"1\"/></body>";
}

// a free sphere of the radius 0.1 m at `pos`
static string Sphere(const string& name, const string& pos) {
  return "<body name=\"" + name + "\" pos=\"" + pos + "\"><freejoint/><geom type=\"sphere\" size=\"0.1\" "
         "mass=\"1\"/></body>";
}

// the model compiled, with its data; the freejoints are in the order of the bodies
struct Scene {
  MjModelPtr model;
  MjDataPtr data;
};

static Scene Load(const string& xml) {
  Scene scene;
  char error[1024];
  scene.model = LoadModelFromString(xml.c_str(), error, sizeof(error));
  EXPECT_THAT(scene.model, NotNull()) << error;
  if (scene.model) scene.data = MakeData(scene.model);
  return scene;
}

// the force on the freejoint of the body `body` along `axis` (0 x, 1 y, 2 z), the bodies being the free ones in
// the order of the model
static mjtNum Force(const Scene& scene, int body, int axis) {
  return scene.data->qfrc_passive[6 * body + axis];
}

// buoyancy of a box with the horizontal area `area` and the submerged depth `depth`
static mjtNum Buoyancy(mjtNum area, mjtNum depth) {
  return kDensity * area * depth * kGravity;
}

// the half-submerged sphere of the radius 0.1 m
static mjtNum HalfSphereBuoyancy() {
  return kDensity * (2.0 / 3.0) * mjPI * 0.1 * 0.1 * 0.1 * kGravity;
}

TEST_F(HydrodynamicsSurfacesTest, EachBodyOfWaterHasItsOwnLevel) {
  // boxes of 0.2 x 0.2 x 0.1 m
  const string half = "0.1 0.1 0.05";
  const string bodies = Box("low_at_the_surface", "-0.5 0 0.1", half) +   // body 0, depth 0.05
                        Box("high_at_the_surface", "2 0 0.4", half) +     // body 1, depth 0.05
                        Box("high_under", "2 0.5 0.1", half) +            // body 1: all of it is under 0.4
                        Box("low_above", "-0.5 0.5 0.4", half);           // body 0: all of it is over 0.1
  Scene scene = Load(WorldModel(kSurfaces, bodies));
  ASSERT_THAT(scene.model, NotNull());
  mj_forward(scene.model.get(), scene.data.get());

  const mjtNum area = 0.2 * 0.2;
  EXPECT_NEAR(Force(scene, 0, 2), Buoyancy(area, 0.05), 1e-9 * Buoyancy(area, 0.05));
  EXPECT_NEAR(Force(scene, 1, 2), Buoyancy(area, 0.05), 1e-9 * Buoyancy(area, 0.05));
  EXPECT_NEAR(Force(scene, 2, 2), Buoyancy(area, 0.1), 1e-9 * Buoyancy(area, 0.1));
  EXPECT_EQ(Force(scene, 3, 2), 0);
}

TEST_F(HydrodynamicsSurfacesTest, AGeomOnDryGroundOrOffTheGridGetsNoWater) {
  const string half = "0.1 0.1 0.05";
  const string bodies = Box("wet", "0 0 0.1", half) +
                        Box("dry_ground", "1.25 0 0.1", half) +
                        Box("east_of_the_grid", "5 0 0.1", half) +
                        Box("west_of_the_grid", "-1.5 0 0.1", half) +
                        Box("north_of_the_grid", "0 1.2 0.1", half) +
                        Box("south_of_the_grid", "0 -1.2 0.1", half);
  Scene scene = Load(WorldModel(kSurfaces, bodies));
  ASSERT_THAT(scene.model, NotNull());
  const mjModel* m = scene.model.get();
  mjData* d = scene.data.get();

  // every body moves along x, so the water would drag it
  for (int b = 0; b < 6; b++) d->qvel[6 * b] = 0.5;
  mj_forward(m, d);

  EXPECT_LT(Force(scene, 0, 0), 0);  // the wet body is slowed and floats
  EXPECT_GT(Force(scene, 0, 2), 0);
  for (int b = 1; b < 6; b++) {
    for (int axis = 0; axis < 6; axis++) {
      EXPECT_EQ(Force(scene, b, axis), 0) << "body " << b << " axis " << axis;
    }
  }
}

TEST_F(HydrodynamicsSurfacesTest, AGridWithNoBodyHasNoWater) {
  const string water = R"(<config key="surfaces" value="-1 -1 0.5 8 4"/>)";
  Scene scene = Load(WorldModel(water, Box("box", "0 0 0.1", "0.1 0.1 0.05")));
  ASSERT_THAT(scene.model, NotNull());
  scene.data->qvel[0] = 0.5;
  mj_forward(scene.model.get(), scene.data.get());
  for (int axis = 0; axis < 6; axis++) EXPECT_EQ(Force(scene, 0, axis), 0);
}

// the body of a geom is the one that holds the centre of its volume: the overhang is not cut off, and a geom
// whose centre is on dry ground gets nothing even where it reaches over water
TEST_F(HydrodynamicsSurfacesTest, TheBodyOfWaterIsChosenByTheCentreOfTheGeom) {
  const string half = "0.3 0.1 0.05";  // 0.6 m along x
  const string bodies = Box("overhang", "0.95 0.5 0.1", half) +           // centre in body 0, reaches x = 1.25
                        Box("dry_centre", "1.05 -0.5 0.1", half);         // centre in column 4, reaches x = 0.75
  Scene scene = Load(WorldModel(kSurfaces, bodies));
  ASSERT_THAT(scene.model, NotNull());
  mj_forward(scene.model.get(), scene.data.get());

  const mjtNum full = Buoyancy(0.6 * 0.2, 0.05);  // the whole 0.6 m of the box, not 0.05 m of it
  EXPECT_NEAR(Force(scene, 0, 2), full, 1e-9 * full);
  EXPECT_EQ(Force(scene, 1, 2), 0);
}

// a centre on the edge between two cells is in the cell with the larger coordinates; the far edge of the grid
// is in its last cell and nothing lies beyond it
TEST_F(HydrodynamicsSurfacesTest, ACentreOnTheEdgeOfACellIsInTheCellOfTheLargerCoordinates) {
  const string bodies = Sphere("wet_to_dry", "1 0.25 0.1") +     // x = 1: between column 3 (body 0) and column 4 (dry)
                        Sphere("dry_to_wet", "1.5 0.25 0.4") +   // x = 1.5: between column 4 and column 5 (body 1)
                        Sphere("first_edge", "-1 0.25 0.1") +    // x = -1: the first edge of the grid, column 0
                        Sphere("last_edge", "3 0.25 0.4") +      // x = 3: the far edge, in column 7
                        Sphere("beyond", "3.0001 0.25 0.4");     // off the grid
  Scene scene = Load(WorldModel(kSurfaces, bodies));
  ASSERT_THAT(scene.model, NotNull());
  mj_forward(scene.model.get(), scene.data.get());

  const mjtNum half = HalfSphereBuoyancy();
  EXPECT_EQ(Force(scene, 0, 2), 0);
  EXPECT_NEAR(Force(scene, 1, 2), half, 1e-9 * half);
  EXPECT_NEAR(Force(scene, 2, 2), half, 1e-9 * half);
  EXPECT_NEAR(Force(scene, 3, 2), half, 1e-9 * half);
  EXPECT_EQ(Force(scene, 4, 2), 0);
}

// ---- one body of water over everything is the flat surface -------------------------------------------------

// waves in a square zone around the origin and a current, as the world instance of the plugin sets them
static const char* const kWavesAndCurrent =
    R"(<config key="current" value="0.2 0.1 -0.03"/>
       <config key="waves" value="0 0.02 2 4.4294469 1 0 0.3  0 0.01 3 5.4249424 0.6 0.8 1.1"/>
       <config key="wave_zones"
               value="1 1 4 -20 -20 20 -20 20 20 -20 20
                      4 -20 -20 20 -20 20 -20 20 20 20 20 -20 20 -20 20 -20 -20"/>)";

// a grid of 20 x 10 cells of 1 m (x from -5 to 15, y from -5 to 5) that one body at `level` covers
static string CoveringGrid(const string& level) {
  string text = "-5 -5 1 20 10 " + level + " 10 ";
  for (int row = 0; row < 10; row++) text += std::to_string(row) + " 0 20 ";
  return "<config key=\"surfaces\" value=\"" + text + "\"/>";
}

static const char* const kFreeShapes = R"(
    <body name="box" pos="0 0 0.1" euler="10 20 30">
      <freejoint/>
      <geom type="box" size="0.1 0.06 0.04" density="600"/>
    </body>
    <body name="capsule" pos="1 0 0.1" euler="40 10 0">
      <freejoint/>
      <geom type="capsule" size="0.03 0.15" density="500"/>
    </body>
    <body name="compound" pos="3 0 0.1" euler="20 -30 5">
      <freejoint/>
      <geom type="box" size="0.08 0.05 0.03" pos="0.05 0 0" density="500"/>
      <geom type="ellipsoid" size="0.06 0.04 0.03" pos="-0.06 0.02 0.01" euler="0 30 0" density="900"/>
    </body>)";

// a hull with an instance of its own: the damping, buoyancy, a current and waves
static string OwnInstanceModel(const string& water, const string& bodies) {
  return R"(
<mujoco>
  <extension>
    <plugin plugin="robosim.hydrodynamics">
      <instance name="hull_water">
        <config key="density" value="1025"/>
        )" + water + R"(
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

static const char* const kHull = R"(
    <body name="hull" pos="0.2 -0.1 -0.02" euler="5 -10 20">
      <freejoint/>
      <geom type="box" size="0.2 0.1 0.1" mass="11.5" pos="0.03 0.01 -0.02" euler="0 0 15"/>
      <plugin instance="hull_water"/>
    </body>)";

// the forces of the two models at a moving state and a time at which the waves are up
static vector<mjtNum> ForcesAtAMovingState(const string& xml) {
  Scene scene = Load(xml);
  vector<mjtNum> forces;
  if (!scene.model) return forces;
  const mjModel* m = scene.model.get();
  mjData* d = scene.data.get();
  for (int i = 0; i < m->nv; i++) d->qvel[i] = 0.8 * std::sin(1.7 * i + 0.4);
  d->time = 0.7;
  mj_forward(m, d);
  forces.assign(d->qfrc_passive, d->qfrc_passive + m->nv);
  return forces;
}

static void ExpectSameForces(const vector<mjtNum>& flat, const vector<mjtNum>& bodies) {
  ASSERT_FALSE(flat.empty());
  ASSERT_EQ(flat.size(), bodies.size());
  mjtNum largest = 0;
  for (size_t i = 0; i < flat.size(); i++) {
    EXPECT_EQ(flat[i], bodies[i]) << "dof " << i;  // bit for bit
    largest = mju_max(largest, mju_abs(flat[i]));
  }
  EXPECT_GT(largest, 0.1);  // the water does act
}

TEST_F(HydrodynamicsSurfacesTest, OneBodyOverEverythingIsTheFlatSurfaceOfTheWorldInstance) {
  const string flat = WorldModel(R"(<config key="surface" value="0.1"/>)" + string(kWavesAndCurrent),
                                 kFreeShapes);
  const string bodies = WorldModel(CoveringGrid("0.1") + string(kWavesAndCurrent), kFreeShapes);
  ExpectSameForces(ForcesAtAMovingState(flat), ForcesAtAMovingState(bodies));
}

TEST_F(HydrodynamicsSurfacesTest, OneBodyOverEverythingIsTheFlatSurfaceOfABodysOwnInstance) {
  const string flat = OwnInstanceModel(R"(<config key="surface" value="0"/>)" + string(kWavesAndCurrent), kHull);
  const string bodies = OwnInstanceModel(CoveringGrid("0") + string(kWavesAndCurrent), kHull);
  ExpectSameForces(ForcesAtAMovingState(flat), ForcesAtAMovingState(bodies));
}

// ---- a body's own instance ---------------------------------------------------------------------------------

// the buoyancy of a hull follows the body of water at its centre of buoyancy; the damping does not
TEST_F(HydrodynamicsSurfacesTest, ABodysOwnInstanceFloatsOnlyOverWater) {
  const string water = R"(<config key="volume" value="0.008"/><config key="height" value="0.2"/>
                          <config key="linear_damping" value="10 10 10 1 1 1"/>)";
  const string text = R"(
<mujoco>
  <extension>
    <plugin plugin="robosim.hydrodynamics">
      <instance name="hull_water">
        <config key="density" value="1000"/>
        )" + water + kSurfaces + R"(
      </instance>
    </plugin>
  </extension>
  <worldbody>
    <body pos="-0.5 0 0.1"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="1"/><plugin instance="hull_water"/></body>
    <body pos="1.25 0 0.1"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="1"/><plugin instance="hull_water"/></body>
    <body pos="2 0 0.4"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="1"/><plugin instance="hull_water"/></body>
    <body pos="2 0.5 0.1"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="1"/><plugin instance="hull_water"/></body>
  </worldbody>
</mujoco>
)";
  Scene scene = Load(text);
  ASSERT_THAT(scene.model, NotNull());
  const mjModel* m = scene.model.get();
  mjData* d = scene.data.get();
  for (int b = 0; b < 4; b++) d->qvel[6 * b] = 0.5;
  mj_forward(m, d);

  // the surface is at the centre of buoyancy of the first and the third body, so half of the volume is under it:
  // the fourth is 0.3 m under its level, the second is on dry ground
  const mjtNum half = kDensity * 0.008 * 0.5 * kGravity;
  EXPECT_NEAR(Force(scene, 0, 2), half, 1e-9 * half);
  EXPECT_EQ(Force(scene, 1, 2), 0);
  EXPECT_NEAR(Force(scene, 2, 2), half, 1e-9 * half);
  EXPECT_NEAR(Force(scene, 3, 2), kDensity * 0.008 * kGravity, 1e-9 * kDensity * 0.008 * kGravity);

  // the damping is the body's own, wherever it is
  for (int b = 0; b < 4; b++) EXPECT_NEAR(Force(scene, b, 0), -10 * 0.5, 1e-9) << "body " << b;
}

// ---- ropes ---------------------------------------------------------------------------------------------------

// a rope of 1 m (11 vertices, radius 1 cm), horizontal along x from 0 to 1 at 0.5 m under the surface; the first
// half is over the body of water at 0.1 m, the second half over dry ground
TEST_F(HydrodynamicsSurfacesTest, ARopeElementIsInTheBodyOfWaterOfItsCentre) {
  const string rope = R"(
    <flexcomp name="rope" type="grid" dim="1" count="11 1 1" spacing="0.1 1 1" pos="0.5 0 -0.5"
              radius="0.01" mass="0.3">
      <contact selfcollide="none"/>
    </flexcomp>)";
  // one body of water over the column 2 (x from 0 to 0.5), in the four rows: one run each
  const string one_column =
      R"(<config key="surfaces" value="-1 -1 0.5 8 4  0.1 4  0 2 1  1 2 1  2 2 1  3 2 1"/>)";

  auto vertical_force = [](const Scene& scene) {
    const mjModel* m = scene.model.get();
    mjtNum sum = 0;
    for (int j = 0; j < m->njnt; j++) {
      if (m->jnt_type[j] == mjJNT_SLIDE && mju_abs(m->jnt_axis[3 * j + 2]) > 0.5) {
        sum += m->jnt_axis[3 * j + 2] * scene.data->qfrc_passive[m->jnt_dofadr[j]];
      }
    }
    return sum;
  };

  // the elements are the halves of the edges, centred at 0.025, 0.075, ... 0.975: ten of the twenty are over the
  // column 2, and each is 0.05 m long
  const mjtNum radius = 0.01;
  const mjtNum per_metre = kDensity * kGravity * mjPI * radius * radius;

  Scene half = Load(WorldModel(one_column, rope));
  ASSERT_THAT(half.model, NotNull());
  mj_forward(half.model.get(), half.data.get());
  EXPECT_NEAR(vertical_force(half), per_metre * 0.5, 1e-9 * per_metre);

  // a rope at 0.3 m, over the body of water at 0.4 m (x from 1.5 to 3), is under its surface: the level of the
  // body is the rope's level (a surface at 0.1 m, or at the plugin's default 0 m, would leave it dry)
  const string high_rope = R"(
    <flexcomp name="rope" type="grid" dim="1" count="11 1 1" spacing="0.1 1 1" pos="2.25 0 0.3"
              radius="0.01" mass="0.3">
      <contact selfcollide="none"/>
    </flexcomp>)";
  Scene high = Load(WorldModel(kSurfaces, high_rope));
  ASSERT_THAT(high.model, NotNull());
  mj_forward(high.model.get(), high.data.get());
  EXPECT_NEAR(vertical_force(high), per_metre, 1e-9 * per_metre);

  // the same rope with the body over all of it floats with twice the force
  const string all = "<config key=\"surfaces\" value=\"-1 -1 0.5 8 4  0.1 4  0 2 2  1 2 2  2 2 2  3 2 2\"/>";
  Scene whole = Load(WorldModel(all, rope));
  ASSERT_THAT(whole.model, NotNull());
  mj_forward(whole.model.get(), whole.data.get());
  EXPECT_NEAR(vertical_force(whole), per_metre, 1e-9 * per_metre);
}

// ---- malformed numbers -----------------------------------------------------------------------------------

struct Refusal {
  const char* surfaces;  // the numbers of the attribute
  const char* reason;    // what the warning says
};

TEST_F(HydrodynamicsSurfacesTest, TheModelIsRefusedWithAWarningThatNamesTheFault) {
  const Refusal refusals[] = {
      {"-1 -1 0.5", "the grid comes first"},
      {"-1 -1 0 8 4", "size of a cell"},
      {"-1 -1 0.5 8.5 4", "number of columns"},
      {"-1 -1 0.5 8 0", "number of rows"},
      {"-1 -1 0.5 8 4  0.1", "header of the body"},
      {"-1 -1 0.5 8 4  0.1 2  0 0 2", "run count"},
      {"-1 -1 0.5 8 4  0.1 1  0 6 4", "stays inside the row"},
      {"-1 -1 0.5 8 4  0.1 1  4 0 1", "last row of the grid"},
      {"-1 -1 0.5 8 4  0.1 1  0 0 2  0.2 1  0 1 2", "both hold the cell in column 1 of row 0"},
      {"-1 -1 0.5 8 4  0.1 2  0 0 3  0 2 2", "both hold the cell in column 2 of row 0"},
  };
  for (const Refusal& refusal : refusals) {
    const string numbers = string("<config key=\"surfaces\" value=\"") + refusal.surfaces + "\"/>";
    const string xml = WorldModel(numbers, Box("box", "0 0 0.1", "0.1 0.1 0.05"));
    char error[1024] = "";
    MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
    EXPECT_EQ(model, nullptr) << refusal.surfaces;
    EXPECT_THAT(string(error), HasSubstr(refusal.reason)) << refusal.surfaces;
  }
}

}  // namespace
}  // namespace mujoco
