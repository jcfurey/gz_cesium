// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cmath>
#include <optional>
#include <set>
#include <string>

namespace gz_cesium {
// Require ground at the center and every corner of the local 2 x 1.4 m
// footprint. The model heading is in the same ENU frame as the tile meshes.
template <class HeightAt>
std::optional<double> footprintHeight(double x, double y, double yaw, HeightAt heightAt) {
  if (!std::isfinite(yaw)) return {};
  const auto center = heightAt(x, y);
  if (!center) return {};
  const double c = std::cos(yaw), s = std::sin(yaw);
  for (double dx : {-1., 1.})
    for (double dy : {-.7, .7})
      if (!heightAt(x + c*dx - s*dy, y + s*dx + c*dy)) return {};
  return center;
}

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
