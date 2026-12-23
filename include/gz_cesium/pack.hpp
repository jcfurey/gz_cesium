// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "gz_cesium/mesh.hpp"
#include <memory>
#include <string>
#include <vector>

namespace gz_cesium {
struct PackOptions {
  std::string name, source;
  std::vector<std::string> credits;
  double latitude{}, longitude{};
  // The pack covers the square that encloses this radius.
  double radius{150.};
  double friction{.8};
  glm::dvec2 spawn{0.};
};

struct PackSummary {
  std::size_t triangles{}, visuals{}, heightChecks{};
  // WGS84 height of the ground at the spawn point. It becomes z = 0.
  double ellipsoidHeight{};
  // A large value can mean that the spawn is on a roof or a tree.
  double spawnAboveLowestNearby{};
};

// Write the schema 1 `cesium_static` pack that Chrono's static world loads.
// Tiles use ENU coordinates about the origin at zero ellipsoid height. Their
// textures move into the pack. Throws if the site has holes, the spawn is
// blocked or the mesh is too large. `directory` must exist.
PackSummary writePack(const std::vector<std::shared_ptr<TileMesh>>& tiles,
    const PackOptions& options, const std::filesystem::path& directory);
}  // namespace gz_cesium
