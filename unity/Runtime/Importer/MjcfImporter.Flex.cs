// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

using System.Xml;
using UnityEngine;

namespace Mujoco {

// RoboWork: import of the <flexcomp> element of a body (fork change 18).
public partial class MjcfImporter {

  // Imports a <flexcomp> element as an MjFlexcomp on a child of the body's object. The element is
  // kept as written (see MjFlexcomp), so a rope (dim="1") and the other flexcomps all survive the
  // import and the scene generation. The compiled form of a flexcomp, which MuJoCo's saved XML
  // writes as the vertex bodies and a <deformable><flex>, is not read: the importer ignores those
  // elements, so a model saved after compiling has lost its flex.
  private void ParseFlexcompChild(XmlElement child, GameObject parentObject) {
    CreateGameObjectWithUniqueName<MjFlexcomp>(parentObject, child);
  }
}
}
