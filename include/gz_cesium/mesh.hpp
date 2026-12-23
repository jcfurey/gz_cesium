// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <CesiumGltf/Model.h>
#include <glm/glm.hpp>
#include <array>
#include <atomic>
#include <filesystem>
#include <memory>
#include <limits>
#include <optional>
#include <vector>

namespace gz_cesium {

struct TileVisual {
  std::filesystem::path uri;
  std::filesystem::path texture;
  glm::dvec4 color{1.};
  double metallic{1.}, roughness{1.};
  bool unlit{}, doubleSided{};
  // This visual's range in TileMesh::triangles.
  std::size_t firstTriangle{}, triangleCount{};
};

struct TileMesh {
  std::uint64_t id{};
  std::filesystem::path directory;
  std::filesystem::path uri;
  glm::dvec3 minimum{std::numeric_limits<double>::max()};
  glm::dvec3 maximum{std::numeric_limits<double>::lowest()};
  std::vector<glm::dvec3> vertices;
  // One entry per vertex. Texture coordinates keep glTF's top-left origin and
  // are zero for untextured visuals.
  std::vector<glm::vec3> normals;
  std::vector<glm::vec2> texcoords;
  std::vector<std::array<std::uint32_t, 3>> triangles;
  std::size_t textureCount{};
  std::size_t textureBytes{}, exportedBytes{};
  std::vector<TileVisual> visuals;

  bool near(const glm::dvec3& position, double radius) const;
  std::optional<double> heightAt(double x, double y) const;
};

// All transforms, including RTC, glTF up axis and node hierarchy, are applied
// in double precision before writing coordinates in the local ENU frame.
std::shared_ptr<TileMesh> prepareMesh(const CesiumGltf::Model& model,
    const glm::dmat4& tileToEcef, const glm::dmat4& ecefToEnu,
    const std::filesystem::path& directory, std::uint64_t id);

glm::dmat4 enuToEcef(double latitudeDegrees, double longitudeDegrees,
                    double ellipsoidHeight);

}  // namespace gz_cesium
