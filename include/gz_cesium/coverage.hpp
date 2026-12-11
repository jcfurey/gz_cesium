// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <set>
#include <string>

namespace gz_cesium {
// Recompute membership every update. Duplicate models must not stand in for
// a missing name, and the origin view is only for preloading.
class StartupCoverage {
 public:
  void begin(const std::set<std::string>& requested) { missing_ = requested; }
  void observe(const std::string& name) { missing_.erase(name); }
  const auto& missing() const { return missing_; }

  bool update(bool stableAndCovered) {
    consecutive_ = stableAndCovered && missing_.empty() ? consecutive_ + 1 : 0;
    return consecutive_ >= 3;
  }

 private:
  std::set<std::string> missing_;
  unsigned consecutive_{};
};
}  // namespace gz_cesium
