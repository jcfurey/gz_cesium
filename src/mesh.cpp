// SPDX-License-Identifier: Apache-2.0
#include "gz_cesium/mesh.hpp"

#include <CesiumGeospatial/Cartographic.h>
#include <CesiumGeospatial/LocalHorizontalCoordinateSystem.h>
#include <CesiumGltf/AccessorUtility.h>
#include <CesiumGltf/AccessorView.h>
#include <CesiumGltf/ExtensionKhrTextureBasisu.h>
#include <CesiumGltf/ExtensionKhrMaterialsUnlit.h>
#include <CesiumGltfContent/GltfUtilities.h>
#include <CesiumImage/ImageAsset.h>
#include <gz/common/ColladaExporter.hh>
#include <gz/common/Image.hh>
#include <gz/common/Material.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/SubMesh.hh>
#include <glm/gtc/matrix_inverse.hpp>
#include <cmath>
#include <numeric>
#include <span>
#include <stdexcept>

namespace gz_cesium {
using CesiumGltfContent::GltfUtilities;

namespace {
// A failed or empty tile never reaches Resources::free. Own only the
// directory created by this load, until all exports have succeeded.
struct PendingTile {
  std::filesystem::path path;
  bool complete{};
  explicit PendingTile(const std::filesystem::path& directory) : path(directory) {
    if (!std::filesystem::create_directories(path))
      throw std::runtime_error("Tile directory already exists: " + path.string());
  }
  ~PendingTile() {
    if (!complete) {
      std::error_code error;
      std::filesystem::remove_all(path, error);
    }
  }
};

void requireExport(const std::filesystem::path& path) {
  if (!std::filesystem::is_regular_file(path) || std::filesystem::file_size(path) == 0)
    throw std::runtime_error("Tile export failed: " + path.string());
}

bool normalizeFinite(glm::dvec3& normal) {
  const double squared = glm::dot(normal, normal);
  if (!(squared > 0.) || !std::isfinite(squared)) return false;
  normal /= std::sqrt(squared);
  return true;
}

void addNormals(gz::common::SubMesh& mesh, std::vector<glm::vec3>& output, const CesiumGltf::NormalAccessorType& normals,
                const glm::dmat3& transform, std::span<const glm::dvec3> points,
                std::span<const std::uint32_t> indices) {
  const bool authored = std::visit(CesiumGltf::StatusFromAccessor{}, normals) == CesiumGltf::AccessorViewStatus::Valid &&
      glm::determinant(transform) != 0.;
  const auto normalTransform = authored ? glm::inverseTranspose(transform) : glm::dmat3(0.);
  std::vector<glm::dvec3> sums;
  for (std::size_t i = 0; i < points.size(); ++i) {
    glm::dvec3 normal(0.);
    if (authored) {
      const auto n = std::visit(CesiumGltf::NormalFromAccessor{static_cast<std::int64_t>(i)}, normals);
      if (n) normal = normalTransform * *n;
    }
    if (!normalizeFinite(normal)) {
      // Some photogrammetry tiles have isolated zero or non-finite normals.
      // Lazily reconstruct only the missing values from the final ENU winding.
      if (sums.empty()) {
        sums.resize(points.size(), glm::dvec3(0.));
        for (std::size_t j = 0; j < indices.size(); j += 3) {
          const auto a = indices[j], b = indices[j+1], c = indices[j+2];
          const auto face = glm::cross(points[b] - points[a], points[c] - points[a]);
          sums[a] += face;
          sums[b] += face;
          sums[c] += face;
        }
      }
      normal = sums[i];
      if (!normalizeFinite(normal)) normal = glm::dvec3(0., 0., 1.);
    }
    mesh.AddNormal(normal.x, normal.y, normal.z);
    output.emplace_back(normal);
  }
}
}  // namespace

glm::dmat4 enuToEcef(double latitude, double longitude, double height) {
  using namespace CesiumGeospatial;
  LocalHorizontalCoordinateSystem frame(Cartographic::fromDegrees(longitude, latitude, height),
      LocalDirection::East, LocalDirection::North, LocalDirection::Up);
  return frame.getLocalToEcefTransformation();
}

bool TileMesh::near(const glm::dvec3& point, double radius) const {
  const auto closest = glm::clamp(glm::dvec2(point), glm::dvec2(minimum), glm::dvec2(maximum));
  return glm::length(glm::dvec2(point) - closest) <= radius;
}

std::optional<double> TileMesh::heightAt(double x, double y) const {
  if (!std::isfinite(x) || !std::isfinite(y) ||
      x < minimum.x - 1e-6 || x > maximum.x + 1e-6 ||
      y < minimum.y - 1e-6 || y > maximum.y + 1e-6) return {};
  std::optional<double> highest;
  for (const auto& face : triangles) {
    const auto& a = vertices[face[0]];
    const auto& b = vertices[face[1]];
    const auto& c = vertices[face[2]];
    const double denominator = (b.y-c.y)*(a.x-c.x) + (c.x-b.x)*(a.y-c.y);
    if (std::abs(denominator) < 1e-12) continue;
    const double u = ((b.y-c.y)*(x-c.x) + (c.x-b.x)*(y-c.y))/denominator;
    const double v = ((c.y-a.y)*(x-c.x) + (a.x-c.x)*(y-c.y))/denominator;
    if (u < -1e-7 || v < -1e-7 || u+v > 1.+1e-7) continue;
    const double z = u*a.z + v*b.z + (1.-u-v)*c.z;
    if (std::isfinite(z) && (!highest || z > *highest)) highest = z;
  }
  return highest;
}

std::shared_ptr<TileMesh> prepareMesh(const CesiumGltf::Model& model,
    const glm::dmat4& tileToEcef, const glm::dmat4& ecefToEnu,
    const std::filesystem::path& directory, std::uint64_t id) {
  auto result = std::make_shared<TileMesh>();
  result->id = id;
  result->directory = directory / ("tile_" + std::to_string(id));
  PendingTile pending(result->directory);
  std::filesystem::create_directories(result->directory/"meshes");
  std::filesystem::create_directories(result->directory/"materials/textures");
  result->uri = result->directory / "meshes/mesh.dae";
  gz::common::Mesh mesh;
  mesh.SetName("cesium_" + std::to_string(id));
  const auto root = ecefToEnu * GltfUtilities::applyGltfUpAxisTransform(
      model, GltfUtilities::applyRtcCenter(model, tileToEcef));
  model.forEachPrimitiveInScene(-1, [&](const CesiumGltf::Model& gltf,
      const CesiumGltf::Node&, const CesiumGltf::Mesh&,
      const CesiumGltf::MeshPrimitive& primitive, const glm::dmat4& node) {
    if (primitive.mode != CesiumGltf::MeshPrimitive::Mode::TRIANGLES) return;
    if (!primitive.attributes.contains("POSITION")) return;
    const auto positions = CesiumGltf::getPositionAccessorView(gltf, primitive);
    const auto vertexCount = std::visit(CesiumGltf::CountFromAccessor{}, positions);
    if (std::visit(CesiumGltf::StatusFromAccessor{}, positions) != CesiumGltf::AccessorViewStatus::Valid ||
        vertexCount <= 0 || static_cast<std::size_t>(vertexCount) > std::numeric_limits<std::uint32_t>::max() - result->vertices.size())
      throw std::runtime_error("Invalid decoded tile positions");
    const auto transform = root * node;
    std::vector<std::uint32_t> indices;
    if (primitive.indices < 0) {
      indices.resize(vertexCount);
      std::iota(indices.begin(), indices.end(), 0u);
    } else {
      std::visit([&](const auto& accessor) {
        using T = std::decay_t<decltype(accessor)>;
        if constexpr (!std::is_same_v<T, std::monostate>) {
          if (accessor.status() != CesiumGltf::AccessorViewStatus::Valid)
            throw std::runtime_error("Invalid decoded tile indices");
          indices.reserve(accessor.size());
          for (std::int64_t i = 0; i < accessor.size(); ++i) indices.push_back(accessor[i]);
        }
      }, CesiumGltf::getIndexAccessorView(gltf, primitive));
    }
    if (indices.empty() || indices.size()%3) throw std::runtime_error("Invalid tile triangle list");
    for (const auto index : indices)
      if (index >= vertexCount) throw std::runtime_error("Tile index out of bounds");
    if (glm::determinant(glm::dmat3(transform)) < 0.)
      for (std::size_t i = 0; i < indices.size(); i += 3) std::swap(indices[i+1], indices[i+2]);

    auto material = std::make_shared<gz::common::Material>();
    const auto& sourceMaterial = CesiumGltf::Model::getSafe(gltf.materials, primitive.material);
    const auto& pbr = sourceMaterial.pbrMetallicRoughness;
    TileVisual visual;
    visual.unlit = sourceMaterial.getExtension<CesiumGltf::ExtensionKhrMaterialsUnlit>() != nullptr;
    visual.doubleSided = sourceMaterial.doubleSided;
    if (pbr) { visual.metallic = pbr->metallicFactor; visual.roughness = pbr->roughnessFactor; }
    gz::math::Color color(1., 1., 1., 1.);
    int uvSet = 0;
    if (pbr) {
      const auto& factor = pbr->baseColorFactor;
      if (factor.size() == 4) color.Set(factor[0], factor[1], factor[2], factor[3]);
      if (pbr->baseColorTexture) {
        const auto& textureInfo = *pbr->baseColorTexture;
        uvSet = textureInfo.texCoord;
        const auto& texture = CesiumGltf::Model::getSafe(gltf.textures, textureInfo.index);
        int imageIndex = texture.source;
        if (const auto* basis = texture.getExtension<CesiumGltf::ExtensionKhrTextureBasisu>())
          imageIndex = basis->source;
        const auto& image = CesiumGltf::Model::getSafe(gltf.images, imageIndex);
        if (image.pAsset && image.pAsset->width > 0 && image.pAsset->height > 0) {
          const auto& pixels = *image.pAsset;
          if (pixels.bytesPerChannel != 1 ||
              pixels.compressedPixelFormat != CesiumImage::GpuCompressedPixelFormat::NONE)
            throw std::runtime_error("Tile texture must decode to 8-bit pixels");
          const auto count = std::size_t(pixels.width)*pixels.height;
          if (pixels.channels < 1 || pixels.channels > 4 || pixels.pixelData.size() < count*pixels.channels)
            throw std::runtime_error("Invalid decoded tile texture");
          std::vector<unsigned char> rgba(count*4);
          const auto* data = reinterpret_cast<const unsigned char*>(pixels.pixelData.data());
          for (std::size_t i = 0; i < count; ++i) {
            rgba[i*4] = data[i*pixels.channels];
            rgba[i*4+1] = data[i*pixels.channels + (pixels.channels >= 3 ? 1 : 0)];
            rgba[i*4+2] = data[i*pixels.channels + (pixels.channels >= 3 ? 2 : 0)];
            rgba[i*4+3] = pixels.channels == 4 ? data[i*4+3] :
                (pixels.channels == 2 ? data[i*2+1] : 255);
          }
          gz::common::Image output;
          output.SetFromData(rgba.data(), pixels.width, pixels.height, gz::common::Image::RGBA_INT8);
          // Ogre2 registers image resources by basename, not absolute path.
          // Include both the per-run directory and tile ID so independent
          // tiles / systems cannot accidentally share the first tile's atlas.
          const auto path = result->directory / "materials/textures" /
              (directory.filename().string() + "_tile_" + std::to_string(id) +
               "_texture_" + std::to_string(mesh.SubMeshCount()) + ".png");
          output.SavePNG(path.string());
          requireExport(path);
          material->SetTextureImage(path.string());
          visual.texture = path;
          result->textureBytes += rgba.size();
          ++result->textureCount;
        }
      }
    }
    material->SetDiffuse(color);
    material->SetAmbient(color);
    material->SetSpecular(gz::math::Color(0, 0, 0, 1));
    material->SetTransparency(1.-color.A());
    visual.color = {color.R(), color.G(), color.B(), color.A()};
    auto submesh = std::make_unique<gz::common::SubMesh>();
    submesh->SetName("primitive_" + std::to_string(mesh.SubMeshCount()));
    submesh->SetPrimitiveType(gz::common::SubMesh::TRIANGLES);
    submesh->SetMaterialIndex(mesh.AddMaterial(material));
    const auto uv = CesiumGltf::getTexCoordAccessorView(gltf, primitive, uvSet);
    const bool hasUv = std::visit(CesiumGltf::StatusFromAccessor{}, uv) == CesiumGltf::AccessorViewStatus::Valid;
    if ((hasUv && std::visit(CesiumGltf::CountFromAccessor{}, uv) != vertexCount) || (!hasUv && !visual.texture.empty()))
      throw std::runtime_error("Missing or incomplete tile texture coordinates");
    const auto base = static_cast<std::uint32_t>(result->vertices.size());
    for (std::int64_t i = 0; i < vertexCount; ++i) {
      const auto position = std::visit(CesiumGltf::PositionFromAccessor{i}, positions);
      if (!position) throw std::runtime_error("Missing tile vertex");
      const auto point = glm::dvec3(transform * glm::dvec4(*position, 1.));
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
        throw std::runtime_error("Non-finite tile vertex");
      result->minimum = glm::min(result->minimum, point);
      result->maximum = glm::max(result->maximum, point);
      result->vertices.push_back(point);
      submesh->AddVertex(point.x, point.y, point.z);
      result->texcoords.emplace_back(0.F);
      if (hasUv) {
        const auto coord = std::visit(CesiumGltf::TexCoordFromAccessor{i}, uv);
        if (!coord || !std::isfinite(coord->x) || !std::isfinite(coord->y))
          throw std::runtime_error("Invalid tile texture coordinate");
        // Gazebo's exporter and loader each flip V. Their round trip keeps
        // Gazebo's internal, image-origin convention, which matches glTF.
        submesh->AddTexCoord(coord->x, coord->y);
        result->texcoords.back() = {coord->x, coord->y};
      }
    }
    addNormals(*submesh, result->normals, CesiumGltf::getNormalAccessorView(gltf, primitive), glm::dmat3(transform),
               std::span<const glm::dvec3>(result->vertices).subspan(base), indices);
    for (const auto index : indices) submesh->AddIndex(index);
    visual.firstTriangle = result->triangles.size();
    visual.triangleCount = indices.size()/3;
    for (std::size_t i = 0; i < indices.size(); i += 3)
      result->triangles.push_back({base+indices[i], base+indices[i+1], base+indices[i+2]});
    result->visuals.push_back(std::move(visual));
    mesh.AddSubMesh(std::move(submesh));
  });
  // Empty render content is valid in a hierarchy, including some OSM building
  // parents. It must not poison the terrain readiness gate for other layers.
  if (result->triangles.empty()) return {};

  gz::common::ColladaExporter exporter;
  exporter.Export(&mesh, (result->directory / "meshes/mesh").string(), false);
  requireExport(result->uri);
  if (result->visuals.size() == 1) {
    // A single primitive already has its own material. Reuse its collider
    // file and Gazebo mesh cache entry instead of exporting it twice.
    result->visuals.front().uri = result->uri;
  } else {
    // SDF material overrides apply to a whole visual. Split only multi-part
    // tiles so each source primitive retains its own unlit and PBR settings.
    for (unsigned i = 0; i < mesh.SubMeshCount(); ++i) {
      gz::common::Mesh part;
      part.SetName("cesium_part_" + std::to_string(id) + "_" + std::to_string(i));
      const auto source = mesh.SubMeshByIndex(i).lock();
      const auto copy = part.AddSubMesh(*source).lock();
      copy->SetMaterialIndex(part.AddMaterial(mesh.MaterialByIndex(source->GetMaterialIndex().value())));
      const auto basename = result->directory / "meshes" / ("visual_" + std::to_string(i));
      gz::common::ColladaExporter partExporter;
      partExporter.Export(&part, basename.string(), false);
      auto& visual = result->visuals[i];
      visual.uri = basename.string() + ".dae";
      requireExport(visual.uri);
    }
  }
  for (const auto& entry : std::filesystem::recursive_directory_iterator(result->directory))
    if (entry.is_regular_file()) result->exportedBytes += entry.file_size();
  pending.complete = true;
  return result;
}
}  // namespace gz_cesium
