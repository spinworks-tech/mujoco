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

using System;
using System.Collections.Generic;
using System.Linq;
using System.Xml;
using UnityEngine;

namespace Mujoco {

// RoboWork: a MuJoCo <flexcomp> (fork change 18). MuJoCo 4 builds a rope from a one-dimensional
// flexcomp (dim="1": a chain of vertex bodies with slide joints, the flex between them and, with
// <edge equality="true"/>, the constraint that keeps each edge its length):
//
//   <body name="hook"> ... <flexcomp name="rope" type="grid" dim="1" count="11 1 1"
//       spacing="1 1 1" radius="0.01" mass="1"> <edge equality="true"/> <pin id="0"/> </flexcomp>
//   </body>
//
// The component keeps the element through scene generation. Put it on a child object of the body
// that carries the flexcomp (or on a root object for the world body), like an MjGeom or an
// MjPluginInstance. It is generic: the attributes and the child elements are stored as text and
// written back unchanged, so every flexcomp type and option the compiler knows works, and so does a
// flexcomp of dim 2 or 3. The pose (pos and a rotation) is the transform of the object. The name is
// the object's name, as for the other components: the flex is named like the flexcomp.
//
// Not covered: the flexcomp is only compiled. Its vertex bodies are made by the compiler and have no
// Unity components, so nothing follows the simulation on the Unity side, and the saved form of a
// compiled model (<deformable><flex> with the vertex bodies written out) is not imported. A flexcomp
// that reads a file (type="mesh", "gmsh", "direct" with file=...) needs the file next to the model.
public class MjFlexcomp : MjComponent {

  // One attribute of the <flexcomp> element.
  [Serializable]
  public struct AttributeEntry {
    public string Key;
    public string Value;
  }

  [Tooltip("The attributes of the flexcomp element, without its name and its pose: the name is the " +
           "name of this object, the pose is its transform. Numbers are separated by spaces.")]
  public List<AttributeEntry> Attributes = new List<AttributeEntry>();

  [Tooltip("The child elements of the flexcomp (<edge>, <pin>, <contact>, <elasticity>, ...), one " +
           "element of MJCF text per entry.")]
  public List<string> ChildElements = new List<string>();

  // The compiled model names the flex like the flexcomp, so MujocoId is the flex's index.
  public override MujocoLib.mjtObj ObjectType => MujocoLib.mjtObj.mjOBJ_FLEX;

  // The attributes that the object carries instead: the name and every way to write the pose.
  private static readonly HashSet<string> _objectAttributes = new HashSet<string> {
      "name", "pos", "quat", "euler", "axisangle", "xyaxes", "zaxis"
  };

  // Sets an attribute, replacing its value if it is already set.
  public void SetAttributeValue(string key, string value) {
    var entry = new AttributeEntry { Key = key, Value = value };
    var index = Attributes.FindIndex(existing => existing.Key == key);
    if (index >= 0) {
      Attributes[index] = entry;
    } else {
      Attributes.Add(entry);
    }
  }

  // Returns the value of an attribute, or null if it is not set.
  public string GetAttributeValue(string key) {
    foreach (var entry in Attributes) {
      if (entry.Key == key) {
        return entry.Value;
      }
    }
    return null;
  }

  protected override void OnParseMjcf(XmlElement mjcf) {
    Attributes.Clear();
    ChildElements.Clear();
    foreach (XmlAttribute attribute in mjcf.Attributes) {
      if (!_objectAttributes.Contains(attribute.Name)) {
        Attributes.Add(new AttributeEntry { Key = attribute.Name, Value = attribute.Value });
      }
    }
    foreach (var child in mjcf.OfType<XmlElement>()) {
      ChildElements.Add(child.OuterXml);
    }
    MjEngineTool.ParseTransformMjcf(mjcf, transform);
  }

  protected override XmlElement OnGenerateMjcf(XmlDocument doc) {
    var mjcf = doc.CreateElement("flexcomp");
    foreach (var entry in Attributes) {
      if (string.IsNullOrEmpty(entry.Key)) {
        throw new InvalidOperationException(
            $"The flexcomp '{name}' has an attribute without a key.");
      }
      if (_objectAttributes.Contains(entry.Key)) {
        throw new InvalidOperationException(
            $"The flexcomp '{name}' sets '{entry.Key}' as an attribute. The name is the name of " +
            "the object and the pose is its transform.");
      }
      mjcf.SetAttribute(entry.Key, entry.Value ?? "");
    }
    MjEngineTool.PositionRotationToMjcf(mjcf, this);
    foreach (var childXml in ChildElements) {
      var fragment = doc.CreateDocumentFragment();
      fragment.InnerXml = childXml;
      mjcf.AppendChild(fragment);
    }
    return mjcf;
  }
}
}
