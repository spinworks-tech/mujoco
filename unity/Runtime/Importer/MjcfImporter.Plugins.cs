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

// Import of the MJCF engine plugin elements: the body-level <plugin> element and the instances of
// the <extension> section that it refers to.
public partial class MjcfImporter {

  // Imports a <plugin> element of a body as an MjPluginInstance on a child of the body's object.
  // Both MJCF forms are read:
  //   <plugin instance="N"/>, with the plugin and its config in <extension><plugin plugin="P">
  //       <instance name="N"><config key="k" value="v"/></instance></plugin></extension>
  //   <plugin plugin="P"><config key="k" value="v"/></plugin>
  // Several bodies that name the same instance each get their own MjPluginInstance with a copy of
  // the config. That is the same model for a plugin whose instances do not share state, as long as
  // the instances are not edited apart.
  private void ParsePluginChild(XmlElement child, GameObject parentObject) {
    if (child.HasAttribute("instance")) {
      var instanceName = child.GetAttribute("instance");
      var pluginName = string.Empty;
      var instanceMjcf = FindPluginInstance(child.OwnerDocument, instanceName, out pluginName);
      if (instanceMjcf == null) {
        Debug.LogWarning(
            $"The plugin instance '{instanceName}' is not defined in an <extension> section. " +
            "Its body keeps no plugin.");
        return;
      }
      var gameObject = CreateGameObjectWithUniqueName<MjPluginInstance>(parentObject, child);
      gameObject.name = instanceName;
      var component = gameObject.GetComponent<MjPluginInstance>();
      component.PluginName = pluginName;
      component.ReadConfigMjcf(instanceMjcf);
    } else {
      CreateGameObjectWithUniqueName<MjPluginInstance>(parentObject, child);
    }
  }

  // Finds <instance name="instanceName"> in the <extension> section of the document. Returns null
  // if there is none. pluginName receives the plugin attribute of the enclosing <plugin>.
  private static XmlElement FindPluginInstance(
      XmlDocument doc, string instanceName, out string pluginName) {
    pluginName = string.Empty;
    foreach (XmlNode extensionNode in doc.DocumentElement.ChildNodes) {
      if (extensionNode is XmlElement extension && extension.Name == "extension") {
        foreach (XmlNode pluginNode in extension.ChildNodes) {
          if (pluginNode is XmlElement plugin && plugin.Name == "plugin") {
            foreach (XmlNode instanceNode in plugin.ChildNodes) {
              if (instanceNode is XmlElement instance && instance.Name == "instance" &&
                  instance.GetAttribute("name") == instanceName) {
                pluginName = plugin.GetAttribute("plugin");
                return instance;
              }
            }
          }
        }
      }
    }
    return null;
  }
}
}
