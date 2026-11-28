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
using System.Globalization;

namespace Mujoco {

// The check of the config of the hydrodynamics plugin (plugin/hydrodynamics in the MuJoCo fork).
// The native plugin rejects the same values, but it does so inside mj_makeData, where the only
// answer to an error is to end the process. The check here makes the same mistakes an exception that
// names the attribute. Keep it in step with the attribute list at the top of hydrodynamics.c.
public partial class MjPluginInstance {

  // The name the native hydrodynamics plugin registers with.
  public const string HydrodynamicsPluginName = "robosim.hydrodynamics";

  partial void ValidateKnownPlugin() {
    if (PluginName != HydrodynamicsPluginName) {
      return;
    }
    var density = ReadNumbers("density", 1);
    ReadNumbers("surface", 1);  // any finite number
    ReadNumbers("current", 3);
    var volume = ReadNumbers("volume", 1);
    ReadNumbers("buoyancy_center", 3);
    var height = ReadNumbers("height", 1);
    var linear = ReadNumbers("linear_damping", 6);
    var quadratic = ReadNumbers("quadratic_damping", 6);
    var addedMass = ReadNumbers("added_mass", 6);

    if (density != null && !(density[0] > 0)) {
      throw ConfigError("density", "must be greater than 0");
    }
    if (volume != null && volume[0] < 0) {
      throw ConfigError("volume", "must not be negative");
    }
    if (volume != null && volume[0] > 0 && (height == null || !(height[0] > 0))) {
      throw ConfigError("height", "must be greater than 0 when volume is set");
    }
    CheckNotNegative("linear_damping", linear);
    CheckNotNegative("quadratic_damping", quadratic);
    CheckNotNegative("added_mass", addedMass);
  }

  // Reads a config attribute as count finite numbers separated by white space. Returns null if the
  // attribute is not set or is blank, which keeps the plugin's default.
  private double[] ReadNumbers(string key, int count) {
    var text = GetConfig(key);
    if (text == null) {
      return null;
    }
    var tokens = text.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
    if (tokens.Length == 0) {
      return null;
    }
    var numbers = new double[tokens.Length];
    for (var i = 0; i < tokens.Length; i++) {
      if (!double.TryParse(tokens[i], NumberStyles.Float, CultureInfo.InvariantCulture,
                           out numbers[i]) || !double.IsFinite(numbers[i])) {
        throw ConfigError(key, $"must hold {count} finite number(s), got '{text}'");
      }
    }
    if (tokens.Length != count) {
      throw ConfigError(key, $"must hold {count} finite number(s), got '{text}'");
    }
    return numbers;
  }

  private void CheckNotNegative(string key, double[] numbers) {
    if (numbers == null) {
      return;
    }
    foreach (var number in numbers) {
      if (number < 0) {
        throw ConfigError(key, "must not hold negative numbers");
      }
    }
  }

  private ArgumentException ConfigError(string key, string problem) {
    return new ArgumentException(
        $"{HydrodynamicsPluginName} instance on '{name}': attribute '{key}' {problem}.");
  }
}
}
