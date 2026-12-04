# Copyright 2026 The Newton Developers
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# ==============================================================================

"""Tests for the added mass of the ellipsoid fluid model."""

import mujoco
import numpy as np
import warp as wp
from absl.testing import absltest

from mujoco.mjx.third_party import mujoco_warp as mjw

# a free body and a hinged child, both with off-centre, rotated ellipsoid-fluid geoms
_CHAIN = """
<mujoco>
  <option density="1000" gravity="0 0 0" timestep="1e-3" wind="{wind}">
    <flag energy="enable"/>
  </option>
  <default>
    <geom density="1000" fluidshape="ellipsoid" fluidcoef="{coef}"/>
  </default>
  <worldbody>
    <body>
      <freejoint/>
      <geom type="box" size=".3 .1 .05" pos=".1 0 .05" euler="10 20 30"/>
      <body pos=".4 0 0">
        <joint axis="0 1 0"/>
        <geom type="ellipsoid" size=".05 .1 .2" pos=".1 0 .2" euler="30 0 20"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""
_QVEL = [0.5, -0.3, 0.2, 1.0, -2.0, 1.5, 3.0]


def _load(coef="0.5 0.25 1.5 1 1", wind="0 0 0"):
  mjm = mujoco.MjModel.from_xml_string(_CHAIN.format(coef=coef, wind=wind))
  mjd = mujoco.MjData(mjm)
  mjd.qvel[:] = _QVEL
  mujoco.mj_forward(mjm, mjd)
  return mjm, mjd


class FluidInertiaTest(absltest.TestCase):
  def test_matches_mujoco(self):
    """M, the fluid force and a rollout match MuJoCo, with drag and a current."""
    mjm, mjd = _load(wind="0.4 0.2 -0.3")
    m, d = mjw.put_model(mjm), mjw.put_data(mjm, mjd)
    mjw.forward(m, d)
    np.testing.assert_allclose(d.M.numpy()[0], mjd.M, rtol=1e-4, atol=1e-4)
    np.testing.assert_allclose(d.qfrc_fluid.numpy()[0], mjd.qfrc_fluid, rtol=1e-3, atol=1e-3)
    np.testing.assert_allclose(d.qfrc_bias.numpy()[0], mjd.qfrc_bias, rtol=1e-3, atol=1e-3)
    np.testing.assert_allclose(d.qacc.numpy()[0], mjd.qacc, rtol=1e-3, atol=1e-3)

    for _ in range(200):
      mujoco.mj_step(mjm, mjd)
      mjw.step(m, d)
    np.testing.assert_allclose(d.qpos.numpy()[0], mjd.qpos, atol=1e-3)

  def test_fluidmass(self):
    """The fluidmass attribute sets the added mass, same as in MuJoCo."""
    xml = _CHAIN.format(coef="0.5 0.25 1.5 1 1", wind="0 0 0").replace(
      'type="box"', 'fluidmass="0.0055 0.0127 0.01457 1e-4 2e-4 -1" type="box"'
    )
    mjm = mujoco.MjModel.from_xml_string(xml)
    mjd = mujoco.MjData(mjm)
    mjd.qvel[:] = _QVEL
    mujoco.mj_forward(mjm, mjd)
    np.testing.assert_allclose(mjm.geom_fluid[0, 6:9], [0.0055, 0.0127, 0.01457])
    m, d = mjw.put_model(mjm), mjw.put_data(mjm, mjd)
    mjw.forward(m, d)
    np.testing.assert_allclose(d.M.numpy()[0], mjd.M, rtol=1e-4, atol=1e-4)
    np.testing.assert_allclose(d.qacc.numpy()[0], mjd.qacc, rtol=1e-3, atol=1e-3)

  def test_density_per_world(self):
    """Added mass follows each world's density."""
    mjm, mjd = _load()
    m, d = mjw.put_model(mjm), mjw.put_data(mjm, mjd, nworld=2)
    m.opt.density = wp.array([1000.0, 300.0], dtype=float)
    mjw.forward(m, d)
    qacc = d.qacc.numpy()
    np.testing.assert_allclose(qacc[0], mjd.qacc, rtol=1e-3, atol=1e-3)
    mjm.opt.density = 300
    mujoco.mj_forward(mjm, mjd)
    np.testing.assert_allclose(qacc[1], mjd.qacc, rtol=1e-3, atol=1e-3)
    self.assertGreater(np.abs(qacc[0] - qacc[1]).max(), 0.1)

  def test_geom_fluid_per_world(self):
    """Drag coefficients and added mass can differ per world."""
    mjm, mjd = _load(wind="0.4 0.2 -0.3")
    fluid = np.repeat(mjm.geom_fluid[None], 2, 0)
    fluid[1, :, 1:6] *= 1.7  # drag and lift coefficients
    fluid[1, :, 6:12] *= 0.6  # added mass and inertia
    m = mjw.put_model(mjm, batch_sizes={"geom_fluid": 2})
    m.geom_fluid.assign(fluid)
    d = mjw.put_data(mjm, mjd, nworld=2)
    mjw.forward(m, d)
    qacc, qfrc_fluid = d.qacc.numpy(), d.qfrc_fluid.numpy()
    for i in range(2):
      mjm.geom_fluid[:] = fluid[i]  # no mj_setConst, which would recompute the added mass
      mujoco.mj_forward(mjm, mjd)
      np.testing.assert_allclose(qfrc_fluid[i], mjd.qfrc_fluid, rtol=1e-3, atol=1e-3)
      np.testing.assert_allclose(qacc[i], mjd.qacc, rtol=1e-3, atol=1e-3)
    self.assertGreater(np.abs(qacc[0] - qacc[1]).max(), 0.1)

  def test_mixed_geoms(self):
    """A body whose fluid geoms sit between geoms without fluid matches MuJoCo, in every integrator."""
    xml = """
    <mujoco>
      <option density="1000" viscosity="1e-3" wind="0.3 0 -0.2" timestep="1e-3"/>
      <default><geom density="1000"/></default>
      <worldbody>
        <body>
          <freejoint/>
          <geom type="box" size=".1 .1 .1"/>
          <geom type="ellipsoid" size=".05 .1 .2" pos=".1 0 .2" fluidshape="ellipsoid"/>
          <geom type="sphere" size=".05" pos="0 .2 0"/>
          <geom type="capsule" size=".05 .1" pos="-.2 0 0" euler="0 90 0" fluidshape="ellipsoid"/>
          <geom type="box" size=".02 .02 .02" pos="0 0 -.2"/>
        </body>
      </worldbody>
    </mujoco>
    """
    for integrator in ("Euler", "implicitfast", "implicit"):
      mjm = mujoco.MjModel.from_xml_string(xml.replace("<option ", f'<option integrator="{integrator}" '))
      mjd = mujoco.MjData(mjm)
      mjd.qvel[:] = _QVEL[:6]
      mujoco.mj_forward(mjm, mjd)
      m, d = mjw.put_model(mjm), mjw.put_data(mjm, mjd)
      self.assertEqual((m.body_fluid_geomadr.numpy()[1], m.body_fluid_geomnum.numpy()[1]), (1, 3))
      for _ in range(100):
        mujoco.mj_step(mjm, mjd)
        mjw.step(m, d)
      np.testing.assert_allclose(d.qvel.numpy()[0], mjd.qvel, rtol=1e-3, atol=1e-3, err_msg=integrator)

  def test_conserves_energy(self):
    """Without drag, the kinetic energy of the body and the fluid moving with it is conserved."""
    mjm, mjd = _load(coef="0 0 0 0 0")
    mjm.opt.integrator = mujoco.mjtIntegrator.mjINT_RK4
    m, d = mjw.put_model(mjm), mjw.put_data(mjm, mjd)
    mjw.forward(m, d)
    energy = d.energy.numpy()[0, 1]
    for _ in range(500):
      mjw.step(m, d)
    self.assertAlmostEqual(d.energy.numpy()[0, 1] / energy, 1, delta=1e-3)


if __name__ == "__main__":
  wp.init()
  absltest.main()
