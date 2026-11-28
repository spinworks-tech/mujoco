// RoboWork fork change 9: site transmission of MjActuator (MJCF `site=` with `gear`). Kept in its own
// partial file so a newer upstream tag merges with few conflicts.

using System;
using System.Xml;
using UnityEngine;

namespace Mujoco {
public partial class MjActuator {

  // The gear vector (CommonParams.Gear) is shared with the other transmissions. For a site it is the
  // 3d translation axis followed by the 3d rotation axis, both in the site's frame (MuJoCo docs,
  // actuator/general `site`). Up to 6 values are written; MuJoCo fills the rest with its default.
  [Tooltip("Site actuation target: force and torque are applied at the site, along the axes given " +
           "by gear (translation axis, then rotation axis, in the site's frame). Mutually " +
           "exclusive with joint and tendon targets.")]
  public MjSite Site;

  private void ParseSiteMjcf(XmlElement mjcf) {
    Site = mjcf.GetObjectReferenceAttribute<MjSite>("site");
  }

  private void CheckSiteTarget() {
    if (Site != null && (Joint != null || Tendon != null)) {
      throw new InvalidOperationException(
        $"Actuator {name} can't have a site target together with a joint or tendon target.");
    }
  }

  private void ValidateSiteTarget() {
    if (Site != null && (Joint != null || Tendon != null)) {
      Debug.LogError(
          $"Actuator {name} can't have a site target together with a joint or tendon target.",
          this);
    }
  }
}
}
