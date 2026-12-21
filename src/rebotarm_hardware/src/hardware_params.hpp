// Copyright 2026 Acumino
//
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

#pragma once

// Hardware parameters from the URDF ros2_control block

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace rebotarm_hardware::detail
{

/// Splits on commas and whitespace.
inline std::vector<std::string> split(const std::string & text)
{
  std::string normalized = text;
  std::replace(normalized.begin(), normalized.end(), ',', ' ');
  std::istringstream stream(normalized);
  std::vector<std::string> items;
  for (std::string item; stream >> item; ) {
    items.push_back(item);
  }
  return items;
}

class Params
{
public:
  explicit Params(const std::unordered_map<std::string, std::string> & params)
  : params_(params) {}

  std::string string(const std::string & key, const std::string & fallback) const
  {
    const auto it = params_.find(key);
    return it == params_.end() ? fallback : it->second;
  }

  std::vector<std::string> list(const std::string & key, const std::vector<std::string> & fallback)
  const
  {
    const auto it = params_.find(key);
    return it == params_.end() ? fallback : split(it->second);
  }

  double number(const std::string & key, double fallback) const
  {
    const auto it = params_.find(key);
    if (it == params_.end()) {
      return fallback;
    }
    try {
      size_t used = 0;
      const double value = std::stod(it->second, &used);
      if (used != it->second.size() || !std::isfinite(value)) {
        throw std::invalid_argument(it->second);
      }
      return value;
    } catch (const std::exception &) {
      throw std::invalid_argument("parameter '" + key + "' is not a number: '" + it->second + "'");
    }
  }

  static unsigned long integer(const std::string & key, const std::string & text)
  {
    try {
      size_t used = 0;
      const unsigned long value = std::stoul(text, &used, 0);  // accepts 0x11 and 17
      if (used != text.size()) {
        throw std::invalid_argument(text);
      }
      return value;
    } catch (const std::exception &) {
      throw std::invalid_argument("parameter '" + key + "' is not an integer: '" + text + "'");
    }
  }

private:
  const std::unordered_map<std::string, std::string> & params_;
};

}  // namespace rebotarm_hardware::detail
