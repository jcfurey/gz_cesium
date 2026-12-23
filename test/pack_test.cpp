// SPDX-License-Identifier: Apache-2.0
#include "gz_cesium/pack.hpp"
#include <gtest/gtest.h>
#include <rapidjson/document.h>
#include <fstream>
#include <functional>
#include <sstream>
#include <unistd.h>

namespace {
using gz_cesium::TileMesh;

class PackTest : public testing::Test {
 protected:
  void SetUp() override {
    directory = std::filesystem::temp_directory_path()/("gz_cesium_pack_"+std::to_string(getpid()));
    std::filesystem::create_directories(directory);
  }
  void TearDown() override { std::filesystem::remove_all(directory); }

  // A square tile of 1 m cells. Texture coordinates follow glTF, with the
  // image's top edge on the north side.
  std::shared_ptr<TileMesh> tile(double x0, double y0, int size, const std::function<double(double, double)>& height) {
    auto mesh = std::make_shared<TileMesh>();
    for (int y = 0; y <= size; ++y) for (int x = 0; x <= size; ++x) {
      const glm::dvec3 point(x0+x, y0+y, height(x0+x, y0+y));
      mesh->vertices.push_back(point);
      mesh->normals.emplace_back(0, 0, 1);
      mesh->texcoords.emplace_back(double(x)/size, 1.-double(y)/size);
      mesh->minimum = glm::min(mesh->minimum, point);
      mesh->maximum = glm::max(mesh->maximum, point);
    }
    const std::uint32_t row = size+1;
    for (std::uint32_t y = 0; y < row-1; ++y) for (std::uint32_t x = 0; x < row-1; ++x) {
      const auto a = y*row+x;
      mesh->triangles.push_back({a, a+1, a+row+1});
      mesh->triangles.push_back({a, a+row+1, a+row});
    }
    gz_cesium::TileVisual visual;
    visual.unlit = true;
    visual.triangleCount = mesh->triangles.size();
    visual.texture = directory/("texture_"+std::to_string(textures++)+".png");
    std::ofstream(visual.texture) << "image";
    mesh->visuals.push_back(visual);
    return mesh;
  }
  gz_cesium::PackOptions options() const {
    gz_cesium::PackOptions result;
    result.name = "test";
    result.latitude = 40.1;
    result.longitude = -88.2;
    result.radius = 20;
    return result;
  }
  std::string failure(const std::vector<std::shared_ptr<TileMesh>>& tiles, const gz_cesium::PackOptions& settings) {
    try { gz_cesium::writePack(tiles, settings, directory); } catch (const std::exception& error) { return error.what(); }
    return "";
  }
  rapidjson::Document manifest() const {
    std::stringstream text;
    text << std::ifstream(directory/"manifest.json").rdbuf();
    rapidjson::Document result;
    result.Parse(text.str().c_str());
    return result;
  }
  std::filesystem::path directory;
  int textures{};
};

double slope(double x, double) { return 188. + .05*x; }

TEST_F(PackTest, ClipsTilesAndPlacesTheSpawnGroundAtZero) {
  auto settings = options();
  settings.spawn = {10, 0};
  const auto summary = gz_cesium::writePack({tile(-30.5, -30.5, 30, slope), tile(-.5, -30.5, 31, slope),
      tile(-30.5, -.5, 30, slope), tile(-.5, -.5, 31, slope)}, settings, directory);
  EXPECT_NEAR(summary.ellipsoidHeight, 188.5, 1e-9);
  EXPECT_EQ(summary.visuals, 4u);
  const auto json = manifest();
  ASSERT_FALSE(json.HasParseError());
  EXPECT_EQ(json["triangles"].GetUint64(), summary.triangles);
  EXPECT_NEAR(json["origin"]["ellipsoid_height"].GetDouble(), 188.5, 1e-9);
  const std::array<double, 3> low{-20, -20, -1.5}, high{20, 20, .5};
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(json["minimum"][i].GetDouble(), low[i], 1e-4);
    EXPECT_NEAR(json["maximum"][i].GetDouble(), high[i], 1e-4);
  }
  ASSERT_GT(json["height_checks_enu"].Size(), 50u);
  for (const auto& sample : json["height_checks_enu"].GetArray())
    EXPECT_NEAR(sample[2].GetDouble(), .05*sample[0].GetDouble()-.5, 1e-4);
  // Collision and visuals each contain every triangle once.
  std::size_t collision = 0, visual = 0;
  const auto faces = [](const std::filesystem::path& file) {
    std::ifstream input(file);
    std::size_t count = 0;
    for (std::string line; std::getline(input, line);) count += line.starts_with("f ");
    return count;
  };
  collision = faces(directory/"collision.obj");
  for (const auto& item : json["visuals"].GetArray()) {
    visual += faces(directory/item["mesh"].GetString());
    EXPECT_TRUE(item["unlit"].GetBool());
    for (const auto* key : {"mesh", "texture"}) EXPECT_TRUE(json["files_sha256"].HasMember(item[key].GetString()));
  }
  EXPECT_EQ(collision, summary.triangles);
  EXPECT_EQ(visual, summary.triangles);
  EXPECT_EQ(json["files_sha256"].MemberCount(), 1u + 4u*3u);
  // `printf image | sha256sum`
  EXPECT_STREQ(json["files_sha256"][json["visuals"][0]["texture"].GetString()].GetString(),
               "6105d6cc76af400325e94d588ce511be5bfdbb73b437dc51eca43917d7a43e3d");
}

TEST_F(PackTest, InterpolatesClippedTexturesWithABottomOrigin) {
  // One pair of triangles spans 200 m, so every written corner is a cut.
  auto large = tile(-100, -100, 1, [](double, double) { return 0.; });
  for (auto& vertex : large->vertices) for (int axis : {0, 1}) if (vertex[axis] > -100) vertex[axis] = 100;
  large->maximum = {100, 100, 0};
  gz_cesium::writePack({large}, options(), directory);
  std::ifstream input(directory/"visuals/0.obj");
  std::vector<glm::dvec2> points, coordinates;
  for (std::string line; std::getline(input, line);) {
    std::istringstream text(line);
    std::string kind;
    glm::dvec2 value;
    text >> kind >> value.x >> value.y;
    if (kind == "v") points.push_back(value);
    if (kind == "vt") coordinates.push_back(value);
  }
  ASSERT_GE(points.size(), 6u);
  ASSERT_EQ(points.size(), coordinates.size());
  for (std::size_t i = 0; i < points.size(); ++i) for (int axis : {0, 1})
    EXPECT_NEAR(coordinates[i][axis], (points[i][axis]+100)/200, 1e-5);
}

TEST_F(PackTest, RejectsMissingTiles) {
  // The east quarter of the site has no tile.
  EXPECT_NE(failure({tile(-30, -30, 40, slope), tile(-30, 10, 40, slope)}, options()).find("no surface near"), std::string::npos);
}

TEST_F(PackTest, RejectsABlockedSpawnAndNamesAClearOne) {
  const auto wall = [](double x, double) { return x > 2 && x < 6 ? 3. : 0.; };
  const auto message = failure({tile(-30, -30, 60, wall)}, options());
  EXPECT_NE(message.find("blocked by an obstacle"), std::string::npos) << message;
  EXPECT_NE(message.find("--spawn -1,0"), std::string::npos) << message;
  EXPECT_FALSE(std::filesystem::exists(directory/"manifest.json"));
  EXPECT_NE(failure({tile(-30, -30, 60, [](double, double y) { return .3*y; })}, options()).find("slopes more than"), std::string::npos);
}

TEST_F(PackTest, ReportsASpawnOnARoof) {
  const auto roof = [](double x, double y) { return std::abs(x) < 8 && std::abs(y) < 8 ? 6. : 0.; };
  EXPECT_NEAR(gz_cesium::writePack({tile(-30, -30, 60, roof)}, options(), directory).spawnAboveLowestNearby, 6., 1e-9);
}
}  // namespace
