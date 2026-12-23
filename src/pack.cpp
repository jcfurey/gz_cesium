// SPDX-License-Identifier: Apache-2.0
#include "gz_cesium/pack.hpp"

#include <glm/geometric.hpp>
#include <openssl/evp.h>
#include <rapidjson/prettywriter.h>
#include <rapidjson/stringbuffer.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>

namespace gz_cesium {
namespace {
// Bullet keeps the triangle index of a static mesh in 21 bits.
constexpr std::size_t maxTriangles = std::size_t(1) << 21;
// Written coordinates are multiples of 0.1 mm.
constexpr double steps = 1e4;
glm::dvec3 rounded(const glm::dvec3& value) { return glm::round(value*steps)/steps + 0.; }

struct Vertex {
  glm::dvec3 position;
  glm::dvec3 normal;
  glm::dvec2 texcoord;
};

struct Part {
  const TileVisual* source{};
  std::vector<Vertex> vertices;
  std::vector<std::array<std::uint32_t, 3>> triangles;
};

std::string at(double x, double y) {
  std::ostringstream text;
  text << std::fixed << std::setprecision(1) << "east " << x << " m, north " << y << " m";
  return text.str();
}

// Cut a triangle at the edges of the square site.
std::vector<Vertex> clip(std::vector<Vertex> polygon, double radius) {
  for (int axis : {0, 1}) for (double side : {-1., 1.}) {
    std::vector<Vertex> result;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
      const auto& a = polygon[i];
      const auto& b = polygon[(i+1)%polygon.size()];
      const double da = radius - side*a.position[axis], db = radius - side*b.position[axis];
      if (da >= 0) result.push_back(a);
      if ((da > 0 && db < 0) || (da < 0 && db > 0)) {
        const double t = da/(da-db);
        Vertex cut{glm::mix(a.position, b.position, t), glm::mix(a.normal, b.normal, t),
                   glm::mix(a.texcoord, b.texcoord, t)};
        cut.position[axis] = side*radius;
        result.push_back(cut);
      }
    }
    polygon = std::move(result);
  }
  return polygon;
}

std::vector<Part> clipTiles(const std::vector<std::shared_ptr<TileMesh>>& tiles, double radius) {
  std::vector<Part> parts;
  for (const auto& tile : tiles) for (const auto& visual : tile->visuals) {
    Part part;
    part.source = &visual;
    constexpr auto unused = std::numeric_limits<std::uint32_t>::max();
    std::vector<std::uint32_t> reused(tile->vertices.size(), unused);
    for (std::size_t i = 0; i < visual.triangleCount; ++i) {
      const auto& face = tile->triangles[visual.firstTriangle+i];
      std::vector<Vertex> polygon;
      bool inside = true;
      for (const auto index : face) {
        const auto& p = tile->vertices[index];
        inside &= std::abs(p.x) <= radius && std::abs(p.y) <= radius;
        polygon.push_back({p, glm::dvec3(tile->normals[index]), glm::dvec2(tile->texcoords[index])});
      }
      if (inside) {
        auto& triangle = part.triangles.emplace_back();
        for (int corner = 0; corner < 3; ++corner) {
          auto& index = reused[face[corner]];
          if (index == unused) {
            index = std::uint32_t(part.vertices.size());
            part.vertices.push_back(polygon[corner]);
          }
          triangle[corner] = index;
        }
        continue;
      }
      polygon = clip(std::move(polygon), radius);
      const auto base = std::uint32_t(part.vertices.size());
      part.vertices.insert(part.vertices.end(), polygon.begin(), polygon.end());
      for (std::uint32_t corner = 2; corner < polygon.size(); ++corner)
        part.triangles.push_back({base, base+corner-1, base+corner});
    }
    if (!part.triangles.empty()) parts.push_back(std::move(part));
  }
  return parts;
}

// Highest surface at a point, like Chrono's terrain height.
class Surface {
 public:
  Surface(const std::vector<Part>& parts, double radius)
      : radius_(radius), columns_(std::size_t(std::ceil(2*radius/cell))+1), cells_(columns_*columns_) {
    for (const auto& part : parts) for (const auto& face : part.triangles) {
      const std::array<glm::dvec3, 3> corners{part.vertices[face[0]].position,
          part.vertices[face[1]].position, part.vertices[face[2]].position};
      const auto low = glm::min(corners[0], glm::min(corners[1], corners[2]));
      const auto high = glm::max(corners[0], glm::max(corners[1], corners[2]));
      for (auto y = index(low.y); y <= index(high.y); ++y)
        for (auto x = index(low.x); x <= index(high.x); ++x)
          cells_[y*columns_+x].push_back(triangles_.size());
      triangles_.push_back(corners);
    }
  }
  // NaN where the site has no surface.
  double height(double x, double y) const {
    double result = -std::numeric_limits<double>::infinity();
    if (std::abs(x) <= radius_ && std::abs(y) <= radius_)
      for (const auto triangle : cells_[index(y)*columns_+index(x)]) {
        const auto& [a, b, c] = triangles_[triangle];
        const double d = (b.y-c.y)*(a.x-c.x) + (c.x-b.x)*(a.y-c.y);
        if (std::abs(d) < 1e-12) continue;
        const double u = ((b.y-c.y)*(x-c.x) + (c.x-b.x)*(y-c.y))/d;
        const double v = ((c.y-a.y)*(x-c.x) + (a.x-c.x)*(y-c.y))/d;
        if (u >= -1e-7 && v >= -1e-7 && u+v <= 1.+1e-7) result = std::max(result, u*a.z + v*b.z + (1-u-v)*c.z);
      }
    return std::isfinite(result) ? result : std::numeric_limits<double>::quiet_NaN();
  }

 private:
  static constexpr double cell = 2.;
  std::size_t index(double value) const {
    return std::size_t(std::clamp((value+radius_)/cell, 0., double(columns_-1)));
  }
  double radius_;
  std::size_t columns_;
  std::vector<std::vector<std::size_t>> cells_;
  std::vector<std::array<glm::dvec3, 3>> triangles_;
};

// Narrow cracks between photogrammetry tiles are normal. A block of four
// empty samples is a missing tile or a gap that a track can fall into.
void checkCoverage(const Surface& surface, double radius) {
  constexpr double spacing = 1.;
  const int count = int(radius/spacing);
  const auto missing = [&](int x, int y) {
    return std::hypot(x, y)*spacing <= radius && std::isnan(surface.height(x*spacing, y*spacing));
  };
  for (int y = -count; y < count; ++y) for (int x = -count; x < count; ++x)
    if (missing(x, y) && missing(x+1, y) && missing(x, y+1) && missing(x+1, y+1))
      throw std::runtime_error("The source has no surface near " + at(x*spacing, y*spacing) +
          ". Move the origin or reduce the radius.");
}

// The dozer faces east. Chrono fits a plane through both track runs, then
// needs clear space for the hull and blade above it.
std::string spawnProblem(const Surface& surface, double x, double y) {
  constexpr double halfLength = 1.1, halfGauge = .8;
  const double center = surface.height(x, y);
  const double fl = surface.height(x+halfLength, y+halfGauge), fr = surface.height(x+halfLength, y-halfGauge);
  const double rl = surface.height(x-halfLength, y+halfGauge), rr = surface.height(x-halfLength, y-halfGauge);
  const double dx = (fl+fr-rl-rr)/(4*halfLength), dy = (fl+rl-fr-rr)/(4*halfGauge);
  if (!std::isfinite(center) || !std::isfinite(dx) || !std::isfinite(dy)) return "has no ground under the tracks";
  if (std::hypot(dx, dy) > .15) return "slopes more than 15%";
  for (double east = -2.5; east <= 3.; east += .25) for (double north = -1.75; north <= 1.75; north += .25) {
    const double height = surface.height(x+east, y+north);
    if (!std::isfinite(height)) return "has a gap beside the dozer";
    if (std::abs(height - (center + dx*east + dy*north)) > .25) return "is uneven or blocked by an obstacle";
  }
  return {};
}

void checkSpawn(const Surface& surface, const PackOptions& options) {
  const auto [x, y] = std::pair(options.spawn.x, options.spawn.y);
  const auto problem = spawnProblem(surface, x, y);
  if (problem.empty()) return;
  auto message = "The spawn at " + at(x, y) + " " + problem + ".";
  std::vector<glm::dvec2> candidates;
  const int count = int(options.radius);
  for (int north = -count; north <= count; ++north) for (int east = -count; east <= count; ++east)
    if (std::hypot(east, north) < options.radius-5) candidates.emplace_back(east, north);
  std::stable_sort(candidates.begin(), candidates.end(), [&](const auto& a, const auto& b) {
    return glm::distance(a, options.spawn) < glm::distance(b, options.spawn);
  });
  const auto clear = std::find_if(candidates.begin(), candidates.end(),
      [&](const auto& point) { return spawnProblem(surface, point.x, point.y).empty(); });
  if (clear == candidates.end()) message += " No clear spawn was found on this site.";
  else message += " The nearest clear spot is --spawn " + std::to_string(int(clear->x)) + "," + std::to_string(int(clear->y)) + ".";
  throw std::runtime_error(message);
}

// Sample the original tiles, away from walls and edges where 0.1 mm of
// rounding could select a different surface.
std::vector<glm::dvec3> surveyHeights(const std::vector<std::shared_ptr<TileMesh>>& tiles,
    const Surface& surface, const PackOptions& options) {
  std::vector<glm::dvec2> points{options.spawn};
  for (int north = -4; north <= 4; ++north) for (int east = -4; east <= 4; ++east)
    points.emplace_back(rounded(glm::dvec3(east, north, 0)*options.radius*.17));
  std::vector<glm::dvec3> result;
  for (const auto& point : points) {
    const double center = surface.height(point.x, point.y);
    bool smooth = std::isfinite(center);
    for (double dx : {-.02, .02}) for (double dy : {-.02, .02})
      smooth &= std::abs(surface.height(point.x+dx, point.y+dy) - center) < .01;
    if (!smooth) continue;
    std::optional<double> highest;
    for (const auto& tile : tiles)
      if (const auto height = tile->heightAt(point.x, point.y); height && (!highest || *height > *highest)) highest = height;
    if (highest) result.emplace_back(point, *highest);
  }
  if (result.empty()) throw std::runtime_error("The site has no smooth ground to survey");
  return result;
}

std::string sha256(const std::filesystem::path& file) {
  std::ifstream input(file, std::ios::binary);
  const std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> hash(EVP_MD_CTX_new(), EVP_MD_CTX_free);
  std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
  unsigned length{};
  std::array<char, 65536> buffer{};
  bool valid = input && hash && EVP_DigestInit_ex(hash.get(), EVP_sha256(), nullptr);
  while (valid && (input.read(buffer.data(), buffer.size()) || input.gcount()))
    valid = EVP_DigestUpdate(hash.get(), buffer.data(), std::size_t(input.gcount()));
  if (!valid || !input.eof() || !EVP_DigestFinal_ex(hash.get(), digest.data(), &length))
    throw std::runtime_error("Cannot hash " + file.string());
  std::ostringstream text;
  for (unsigned i = 0; i < length; ++i) text << std::hex << std::setfill('0') << std::setw(2) << unsigned(digest[i]);
  return text.str();
}

std::ofstream create(const std::filesystem::path& file) {
  std::ofstream output(file);
  if (!output) throw std::runtime_error("Cannot write " + file.string());
  output << std::fixed;
  return output;
}

void finish(std::ofstream& output, const std::filesystem::path& file) {
  output.close();
  if (!output) throw std::runtime_error("Cannot write " + file.string());
}

void writeVisual(const Part& part, const std::filesystem::path& mesh, const std::filesystem::path& texture) {
  auto material = mesh;
  material.replace_extension(".mtl");
  auto mtl = create(material);
  const auto& color = part.source->color;
  mtl << "newmtl tile\nKa 0 0 0\nKd " << color.x << ' ' << color.y << ' ' << color.z << "\nKs 0 0 0\n";
  if (!texture.empty()) mtl << "map_Kd " << texture.filename().string() << '\n';
  finish(mtl, material);
  auto obj = create(mesh);
  obj << "mtllib " << material.filename().string() << "\nusemtl tile\n" << std::setprecision(4);
  for (const auto& v : part.vertices) obj << "v " << v.position.x << ' ' << v.position.y << ' ' << v.position.z << '\n';
  for (const auto& v : part.vertices) obj << "vn " << v.normal.x << ' ' << v.normal.y << ' ' << v.normal.z << '\n';
  obj << std::setprecision(6);
  // glTF images start at the top. OBJ images start at the bottom.
  for (const auto& v : part.vertices) obj << "vt " << v.texcoord.x << ' ' << 1.-v.texcoord.y << '\n';
  for (const auto& face : part.triangles) {
    obj << 'f';
    for (const auto index : face) obj << ' ' << index+1 << '/' << index+1 << '/' << index+1;
    obj << '\n';
  }
  finish(obj, mesh);
}

// Join the parts at shared vertices so that neighbouring tiles connect.
void writeCollision(const std::vector<Part>& parts, const std::filesystem::path& file) {
  auto obj = create(file);
  obj << std::setprecision(4);
  std::map<std::array<std::int64_t, 3>, std::size_t> shared;
  std::vector<std::array<std::size_t, 3>> triangles;
  for (const auto& part : parts) for (const auto& face : part.triangles) {
    auto& triangle = triangles.emplace_back();
    for (int corner = 0; corner < 3; ++corner) {
      const auto& p = part.vertices[face[corner]].position;
      const auto [entry, added] = shared.try_emplace(
          {std::llround(p.x*steps), std::llround(p.y*steps), std::llround(p.z*steps)}, shared.size()+1);
      if (added) obj << "v " << p.x << ' ' << p.y << ' ' << p.z << '\n';
      triangle[corner] = entry->second;
    }
  }
  for (const auto& face : triangles) obj << "f " << face[0] << ' ' << face[1] << ' ' << face[2] << '\n';
  finish(obj, file);
}
}  // namespace

PackSummary writePack(const std::vector<std::shared_ptr<TileMesh>>& tiles,
    const PackOptions& options, const std::filesystem::path& directory) {
  if (!std::isfinite(options.radius) || options.radius < 10 || options.radius > 1000)
    throw std::runtime_error("The radius must be 10 to 1000 m");
  if (!std::isfinite(options.friction) || options.friction < 0) throw std::runtime_error("The friction must be 0 or more");
  if (!(glm::length(options.spawn) <= options.radius-5))
    throw std::runtime_error("The spawn must be at least 5 m inside the radius");
  auto parts = clipTiles(tiles, options.radius);
  const Surface surface(parts, options.radius);
  checkCoverage(surface, options.radius);
  checkSpawn(surface, options);
  auto survey = surveyHeights(tiles, surface, options);

  PackSummary summary;
  summary.ellipsoidHeight = rounded(glm::dvec3(surface.height(options.spawn.x, options.spawn.y))).x;
  for (double north = -25; north <= 25; north += 1) for (double east = -25; east <= 25; east += 1) {
    const double height = surface.height(options.spawn.x+east, options.spawn.y+north);
    if (std::isfinite(height))
      summary.spawnAboveLowestNearby = std::max(summary.spawnAboveLowestNearby, summary.ellipsoidHeight-height);
  }
  glm::dvec3 minimum(std::numeric_limits<double>::max()), maximum(std::numeric_limits<double>::lowest());
  for (auto& part : parts) {
    for (auto& vertex : part.vertices) {
      vertex.position.z -= summary.ellipsoidHeight;
      vertex.position = rounded(vertex.position);
    }
    // Rounding can collapse slivers, which have no usable contact normal.
    std::erase_if(part.triangles, [&](const auto& face) {
      const auto& a = part.vertices[face[0]].position;
      return glm::length(glm::cross(part.vertices[face[1]].position-a, part.vertices[face[2]].position-a)) < 1e-7;
    });
    for (const auto& face : part.triangles) for (const auto index : face) {
      minimum = glm::min(minimum, part.vertices[index].position);
      maximum = glm::max(maximum, part.vertices[index].position);
    }
    summary.triangles += part.triangles.size();
  }
  std::erase_if(parts, [](const auto& part) { return part.triangles.empty(); });
  if (summary.triangles > maxTriangles)
    throw std::runtime_error("The site has " + std::to_string(summary.triangles) + " triangles. Chrono accepts at most " +
        std::to_string(maxTriangles) + ". Reduce the radius or raise --detail.");

  std::vector<std::string> files{"collision.obj"};
  writeCollision(parts, directory/files.front());
  std::filesystem::create_directories(directory/"visuals");
  rapidjson::StringBuffer buffer;
  rapidjson::PrettyWriter<rapidjson::StringBuffer> out(buffer);
  const auto numbers = [&](const char* key, const auto& vector, int count) {
    if (key) out.Key(key);
    out.StartArray(); for (int i = 0; i < count; ++i) out.Double(vector[i]); out.EndArray();
  };
  out.SetFormatOptions(rapidjson::kFormatSingleLineArray);
  out.StartObject();
  out.Key("schema"); out.Int(1);
  out.Key("name"); out.String(options.name.c_str());
  out.Key("mode"); out.String("cesium_static");
  out.Key("axes"); out.String("east,north,up");
  out.Key("frame"); out.String("odom");
  out.Key("source"); out.String(options.source.c_str());
  out.Key("credits"); out.StartArray(); for (const auto& credit : options.credits) out.String(credit.c_str()); out.EndArray();
  out.Key("origin"); out.StartObject();
  out.Key("latitude"); out.Double(options.latitude);
  out.Key("longitude"); out.Double(options.longitude);
  out.Key("ellipsoid_height"); out.Double(summary.ellipsoidHeight);
  out.EndObject();
  out.Key("radius_m"); out.Double(options.radius);
  numbers("spawn", options.spawn, 2);
  out.Key("friction"); out.Double(options.friction);
  out.Key("collision"); out.String(files.front().c_str());
  out.Key("triangles"); out.Uint64(summary.triangles);
  numbers("minimum", minimum, 3);
  numbers("maximum", maximum, 3);
  out.Key("height_checks_enu"); out.StartArray();
  for (auto& sample : survey) { sample.z -= summary.ellipsoidHeight; numbers(nullptr, rounded(sample), 3); }
  out.EndArray();
  out.Key("visuals"); out.StartArray();
  for (const auto& part : parts) {
    const auto stem = "visuals/" + std::to_string(summary.visuals++);
    const auto mesh = stem + ".obj";
    auto texture = part.source->texture.empty() ? std::string() : stem + part.source->texture.extension().string();
    writeVisual(part, directory/mesh, texture);
    files.push_back(mesh);
    files.push_back(stem + ".mtl");
    if (!texture.empty()) {
      std::filesystem::rename(part.source->texture, directory/texture);
      files.push_back(texture);
    }
    out.StartObject();
    out.Key("mesh"); out.String(mesh.c_str());
    out.Key("texture"); out.String(texture.c_str());
    out.Key("unlit"); out.Bool(part.source->unlit);
    out.EndObject();
  }
  out.EndArray();
  out.Key("files_sha256"); out.StartObject();
  for (const auto& file : files) { out.Key(file.c_str()); out.String(sha256(directory/file).c_str()); }
  out.EndObject();
  out.EndObject();
  auto manifest = create(directory/"manifest.json");
  manifest << buffer.GetString() << '\n';
  finish(manifest, directory/"manifest.json");
  summary.heightChecks = survey.size();
  return summary;
}
}  // namespace gz_cesium
