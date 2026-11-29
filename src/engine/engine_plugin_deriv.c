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

#include "engine/engine_plugin_deriv.h"

#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjplugin.h>
#include <mujoco/mjtype.h>
#include "engine/engine_core_util.h"
#include "engine/engine_derivative.h"
#include "engine/engine_memory.h"
#include "engine/engine_plugin.h"
#include "engine/engine_util_blas.h"
#include "engine/engine_util_errmem.h"


//------------------------- derivatives of plugin passive forces -----------------------------------

// add J'*D*J to qDeriv, J: com Jacobian of body with rows [jacp; jacr] (6 x nv)
//   D = d [force; torque] / d [com velocity; angular velocity], 6x6 row-major, world frame
void mjd_addBodyVelDeriv(const mjModel* m, mjData* d, int body, const mjtNum D[36]) {
  int nv = m->nv;

  // welded to the world: no dofs, nothing to add
  int weld = m->body_weldid[body];
  if (!m->body_dofnum[weld]) {
    return;
  }

  // dof chain of body: the last dof of its weld body and that dof's ancestors,
  //   which are the columns of that dof's qDeriv row up to and including the diagonal
  int last = m->body_dofadr[weld] + m->body_dofnum[weld] - 1;
  int nchain = m->D_diag[last] + 1;
  const int* chain = m->D_colind + m->D_rowadr[last];

  mj_markStack(d);
  mjtNum* jac = mjSTACKALLOC(d, 6*nv, mjtNum);
  mjtNum* J = mjSTACKALLOC(d, 6*nchain, mjtNum);
  mjtNum* BJ = mjSTACKALLOC(d, 6*nchain, mjtNum);
  mjtNum* H = mjSTACKALLOC(d, nchain*nchain, mjtNum);
  mjtNum B[36];

  // com Jacobian with rows [jacp; jacr], restricted to the chain
  mj_jacBodyCom(m, d, jac, jac + 3*nv, body);
  for (int i=0; i < 6; i++) {
    for (int j=0; j < nchain; j++) {
      J[i*nchain+j] = jac[i*nv+chain[j]];
    }
  }

  // make B symmetric if integrator is IMPLICITFAST, except for free rigid subtrees,
  //   as in mjd_ellipsoidFluid
  if (m->opt.integrator == mjINT_IMPLICITFAST && !mj_isFreeBody(m, m->body_rootid[body])) {
    mju_symmetrize(B, D, 6);
  } else {
    mju_copy(B, D, 36);
  }

  // H = J'*B*J
  mju_mulMatMat(BJ, B, J, 6, 6, nchain);
  mju_mulMatTMat(H, J, BJ, 6, nchain, nchain);

  // add H to qDeriv: the row of each chain dof holds all chain dofs, columns are increasing
  for (int i=0; i < nchain; i++) {
    int adr = m->D_rowadr[chain[i]];
    int k = 0;
    for (int j=0; j < nchain; j++) {
      while (m->D_colind[adr+k] < chain[j]) {
        k++;
      }
      d->qDeriv[adr+k] += H[i*nchain+j];
    }
  }

  mj_freeStack(d);
}


// add (d qfrc_passive / d qvel) of passive plugins to qDeriv
void mjd_pluginPassive_vel(const mjModel* m, mjData* d) {
  if (m->nplugin) {
    const int nslot = mjp_pluginCount();

    // iterate over plugins, call passive_dvel if type is mjPLUGIN_PASSIVE
    for (int i=0; i < m->nplugin; i++) {
      const int slot = m->plugin[i];
      const mjpPlugin* plugin = mjp_getPluginAtSlotUnsafe(slot, nslot);
      if (!plugin) {
        mjERROR("invalid plugin slot: %d", slot);
      }
      if ((plugin->capabilityflags & mjPLUGIN_PASSIVE) && plugin->passive_dvel) {
        plugin->passive_dvel(m, d, i);
      }
    }
  }
}
