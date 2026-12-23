// SPDX-License-Identifier: Apache-2.0
// Save one site from a 3D Tiles source as a static terrain pack for Chrono.
#include "gz_cesium/credentials.hpp"
#include "gz_cesium/pack.hpp"
#include "gz_cesium/retry_accessor.hpp"
#include "gz_cesium/task_pool.hpp"
#include <Cesium3DTilesContent/registerAllTileContentTypes.h>
#include <Cesium3DTilesSelection/IPrepareRendererResources.h>
#include <Cesium3DTilesSelection/Tile.h>
#include <Cesium3DTilesSelection/Tileset.h>
#include <Cesium3DTilesSelection/TilesetExternals.h>
#include <Cesium3DTilesSelection/ViewState.h>
#include <Cesium3DTilesSelection/ViewUpdateResult.h>
#include <CesiumCurl/CurlAssetAccessor.h>
#include <CesiumGeometry/OrientedBoundingBox.h>
#include <CesiumUtility/CreditSystem.h>
#include <spdlog/sinks/null_sink.h>
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <iostream>
#include <mutex>
#include <set>
#include <unistd.h>

namespace cs = Cesium3DTilesSelection;
using Clock = std::chrono::steady_clock;

namespace {
constexpr auto usage = R"(Usage: gz_cesium_export --origin LAT,LON --output DIRECTORY [options]

Save the terrain around a point as a static world pack for Chrono. The ground
at the spawn becomes z = 0. The output directory must not exist yet.

  --origin LAT,LON      Center of the site in WGS84 degrees
  --output DIRECTORY    New pack directory. Its name becomes the pack name
  --radius METERS       Half the width of the square site, 10 to 1000 (default 150)
  --detail METERS       Largest geometric error to accept in a tile (default 1)
  --spawn EAST,NORTH    Dozer start relative to the origin in meters (default 0,0)
  --friction VALUE      Ground friction coefficient (default 0.8)
  --ion-asset ID        Cesium ion asset (default 2275207, Google Photorealistic 3D Tiles)
  --url URL             Read this http, https or file tileset instead of Cesium ion
  --timeout SECONDS     Give up after this long (default 1800)

Cesium ion needs a token in CESIUM_ION_TOKEN_FILE or CESIUM_ION_TOKEN.
)";

struct Options {
  gz_cesium::PackOptions pack;
  std::filesystem::path output;
  std::string url;
  std::int64_t asset{2275207};
  double detail{1.}, timeout{1800.};
};

double number(const std::string& option, std::string_view text) {
  double value{};
  const auto [end, error] = std::from_chars(text.data(), text.data()+text.size(), value);
  if (error != std::errc() || end != text.data()+text.size() || !std::isfinite(value))
    throw std::invalid_argument(option + " needs a number, got \"" + std::string(text) + "\"");
  return value;
}

glm::dvec2 pair(const std::string& option, std::string_view text) {
  const auto comma = text.find(',');
  if (comma == text.npos) throw std::invalid_argument(option + " needs two numbers separated by a comma");
  return {number(option, text.substr(0, comma)), number(option, text.substr(comma+1))};
}

Options parse(int argc, char** argv) {
  Options options;
  bool origin = false;
  for (int i = 1; i < argc; ++i) {
    const std::string option = argv[i];
    if (++i >= argc) throw std::invalid_argument(option + " needs a value. Run with --help for the options.");
    const std::string value = argv[i];
    if (option == "--origin") {
      const auto point = pair(option, value);
      if (std::abs(point.x) > 90 || std::abs(point.y) > 180) throw std::invalid_argument("--origin is outside the globe");
      options.pack.latitude = point.x;
      options.pack.longitude = point.y;
      origin = true;
    } else if (option == "--output") options.output = std::filesystem::absolute(value).lexically_normal();
    else if (option == "--radius") options.pack.radius = number(option, value);
    else if (option == "--detail") options.detail = number(option, value);
    else if (option == "--spawn") options.pack.spawn = pair(option, value);
    else if (option == "--friction") options.pack.friction = number(option, value);
    else if (option == "--ion-asset") options.asset = std::int64_t(number(option, value));
    else if (option == "--url") options.url = value;
    else if (option == "--timeout") options.timeout = number(option, value);
    else throw std::invalid_argument("Unknown option " + option + ". Run with --help for the options.");
  }
  if (!origin || options.output.empty()) throw std::invalid_argument("--origin and --output are required. Run with --help for the options.");
  if (!options.output.has_filename()) options.output = options.output.parent_path();
  if (options.pack.radius < 10 || options.pack.radius > 1000) throw std::invalid_argument("--radius must be 10 to 1000");
  if (options.detail <= 0 || options.timeout <= 0 || options.asset <= 0)
    throw std::invalid_argument("--detail, --timeout and --ion-asset must be positive");
  if (!options.url.empty() && !options.url.starts_with("https://") && !options.url.starts_with("http://") && !options.url.starts_with("file://"))
    throw std::invalid_argument("--url must start with https://, http:// or file://");
  if (std::filesystem::exists(options.output)) throw std::invalid_argument(options.output.string() + " already exists");
  options.pack.name = options.output.filename().string();
  options.pack.source = options.url.empty() ? "Cesium ion asset " + std::to_string(options.asset) : "3D Tiles URL";
  return options;
}

// Build beside the output so that a failed export never looks like a pack.
struct Workspace {
  std::filesystem::path path;
  explicit Workspace(const std::filesystem::path& output)
      : path(output.string() + ".partial-" + std::to_string(getpid())) {
    std::filesystem::create_directories(output.parent_path());
    if (!std::filesystem::create_directory(path)) throw std::runtime_error(path.string() + " already exists");
  }
  ~Workspace() { std::error_code ignored; std::filesystem::remove_all(path, ignored); }
};

// The first problem reported by any worker thread.
class Failure {
 public:
  void set(const std::string& message) { std::lock_guard lock(mutex_); if (message_.empty()) message_ = message; }
  void check() { std::lock_guard lock(mutex_); if (!message_.empty()) throw std::runtime_error(gz_cesium::redact(message_)); }
 private:
  std::mutex mutex_;
  std::string message_;
};

struct Resource { std::shared_ptr<gz_cesium::TileMesh> mesh; };

class Resources final : public cs::IPrepareRendererResources {
 public:
  Resources(const glm::dmat4& ecefToEnu, std::filesystem::path directory, std::shared_ptr<Failure> failure)
      : ecefToEnu_(ecefToEnu), directory_(std::move(directory)), failure_(std::move(failure)) {}
  CesiumAsync::Future<cs::TileLoadResultAndRenderResources> prepareInLoadThread(
      const CesiumAsync::AsyncSystem& async, cs::TileLoadResult&& result,
      const glm::dmat4& transform, const std::any&) override {
    Resource* resource = nullptr;
    try {
      if (const auto* model = std::get_if<CesiumGltf::Model>(&result.contentKind))
        if (auto mesh = gz_cesium::prepareMesh(*model, transform, ecefToEnu_, directory_, nextId_++))
          resource = new Resource{std::move(mesh)};
    } catch (const std::exception& error) {
      failure_->set(std::string("Cannot convert a tile: ") + error.what());
      result.state = cs::TileLoadResultState::Failed;
    }
    return async.createResolvedFuture(cs::TileLoadResultAndRenderResources{std::move(result), resource});
  }
  void* prepareInMainThread(cs::Tile&, void* loaded) override { return loaded; }
  void free(cs::Tile&, void* loaded, void* main) noexcept override {
    delete static_cast<Resource*>(loaded);
    delete static_cast<Resource*>(main);
  }
  void* prepareRasterInLoadThread(CesiumImage::ImageAsset&, const std::any&) override { return nullptr; }
  void* prepareRasterInMainThread(CesiumRasterOverlays::RasterOverlayTile&, void*) override { return nullptr; }
  void freeRaster(const CesiumRasterOverlays::RasterOverlayTile&, void*, void*) noexcept override {}
  void attachRasterInMainThread(const cs::Tile&, int32_t,
      const CesiumRasterOverlays::RasterOverlayTile&, void*, const glm::dvec2&, const glm::dvec2&) override {}
  void detachRasterInMainThread(const cs::Tile&, int32_t,
      const CesiumRasterOverlays::RasterOverlayTile&, void*) noexcept override {}

 private:
  glm::dmat4 ecefToEnu_;
  std::filesystem::path directory_;
  std::shared_ptr<Failure> failure_;
  std::atomic<std::uint64_t> nextId_{0};
};

// Refine by the tile's own error in meters instead of by its size on a screen.
class GeometricError final : public cs::ViewStateMeasureDelegate {
 public:
  double computeSelectionMeasure(const cs::ViewState&, const cs::Tile& tile, double, std::uint32_t) const override {
    return tile.getGeometricError();
  }
};

// Provider credits arrive as HTML. Keep their text and image descriptions.
std::string plainText(std::string html) {
  html = std::regex_replace(html, std::regex("<img[^>]*\\balt=[\"']([^\"']*)[\"'][^>]*>", std::regex::icase), "$1");
  html = std::regex_replace(html, std::regex("<[^>]*>"), " ");
  html = std::regex_replace(html, std::regex("\\s+"), " ");
  return std::regex_replace(html, std::regex("^ | $"), "");
}

std::vector<std::shared_ptr<gz_cesium::TileMesh>> loadTiles(Options& options, const std::filesystem::path& directory) {
  Cesium3DTilesContent::registerAllTileContentTypes();
  const auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(options.timeout));
  const auto failure = std::make_shared<Failure>();
  const auto toEcef = gz_cesium::enuToEcef(options.pack.latitude, options.pack.longitude, 0.);
  CesiumAsync::AsyncSystem async(std::make_shared<gz_cesium::TaskPool>(4));
  const auto accessor = std::make_shared<gz_cesium::RetryAccessor>(std::make_shared<CesiumCurl::CurlAssetAccessor>());
  const auto credits = std::make_shared<CesiumUtility::CreditSystem>();
  // Native logs can contain signed URLs. Failures are reported below instead.
  auto logger = std::make_shared<spdlog::logger>("gz_cesium_export", std::make_shared<spdlog::sinks::null_sink_mt>());
  cs::TilesetExternals externals{accessor, std::make_shared<Resources>(glm::inverse(toEcef), directory, failure), async, credits, logger};
  cs::TilesetOptions settings;
  settings.maximumScreenSpaceError = options.detail;
  settings.maximumSimultaneousTileLoads = 8;
  settings.preloadSiblings = false;
  settings.preloadAncestors = false;
  settings.enforceCulledScreenSpaceError = false;
  settings.forbidHoles = true;
  settings.enableFogCulling = false;
  settings.enableOcclusionCulling = false;
  settings.enableLodTransitionPeriod = false;
  settings.contentOptions.generateMissingNormalsSmooth = true;
  settings.contentOptions.primitiveModeOptions.convertTriangleStrip = true;
  settings.contentOptions.primitiveModeOptions.convertTriangleFan = true;
  settings.loadErrorCallback = [failure](const cs::TilesetLoadFailureDetails& details) {
    failure->set("Cannot load the tileset (HTTP " + std::to_string(details.statusCode) + "): " + details.message);
  };
  auto tileset = options.url.empty()
      ? std::make_unique<cs::Tileset>(externals, options.asset, gz_cesium::ionToken(), settings)
      : std::make_unique<cs::Tileset>(externals, options.url, settings);

  // A tall box covers the site at any ground height on Earth.
  const double low = -500., high = 9000., radius = options.pack.radius;
  const glm::dvec3 center(toEcef*glm::dvec4(0, 0, (low+high)/2, 1));
  const auto axes = glm::dmat3(toEcef)*glm::dmat3(radius, 0, 0, 0, radius, 0, 0, 0, (high-low)/2);
  const std::vector<cs::ViewState> views{cs::ViewState(CesiumGeometry::OrientedBoundingBox(center, axes), std::make_shared<GeometricError>())};

  std::vector<std::shared_ptr<gz_cesium::TileMesh>> meshes;
  std::exception_ptr problem;
  try {
    std::vector<const cs::Tile*> previous;
    auto reported = Clock::now();
    for (int stable = 0; stable < 5;) {
      if (Clock::now() > deadline) throw std::runtime_error("The tiles did not finish loading before the timeout");
      accessor->tick();
      async.dispatchMainThreadTasks();
      const auto& update = tileset->updateViewGroup(tileset->getDefaultViewGroup(), views);
      async.dispatchMainThreadTasks();
      tileset->loadTiles();
      failure->check();
      if (accessor->failures) {
        const unsigned status = accessor->failedStatus;
        throw std::runtime_error("A download failed" + (status ? " with HTTP " + std::to_string(status) : std::string()) +
            (status == 401 || status == 403 ? ". Check the Cesium ion token and its access to this asset." : ""));
      }
      std::vector<const cs::Tile*> selected;
      for (const auto& tile : update.tilesToRenderThisFrame) selected.push_back(tile.get());
      const double progress = tileset->getRootTile() ? tileset->computeLoadProgress() : 0.;
      stable = progress >= 99.99 && !accessor->pending && !selected.empty() && selected == previous ? stable+1 : 0;
      previous = std::move(selected);
      if (Clock::now()-reported > std::chrono::seconds(5)) {
        reported = Clock::now();
        std::cerr << "Loading " << int(progress) << "%, " << previous.size() << " tiles selected\n";
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    for (const auto* tile : previous) {
      // Native can select a failed tile, which would leave a hole.
      if (tile->getState() == cs::TileLoadState::Failed) throw std::runtime_error("A tile failed to load");
      const auto* content = tile->getContent().getRenderContent();
      if (content && content->getRenderResources()) meshes.push_back(static_cast<Resource*>(content->getRenderResources())->mesh);
    }
    std::set<std::string> lines;
    for (const auto credit : credits->getSnapshot().currentCredits)
      if (auto line = plainText(credits->getHtml(credit)); !line.empty()) lines.insert(std::move(line));
    options.pack.credits.assign(lines.begin(), lines.end());
  } catch (...) { problem = std::current_exception(); }

  // Release the tileset, but never wait on a stalled connection.
  accessor->stop();
  const auto released = tileset->getAsyncDestructionCompleteEvent();
  tileset.reset();
  const auto patience = Clock::now() + std::chrono::seconds(3);
  while (!released.isReady() && Clock::now() < patience) {
    accessor->tick();
    async.dispatchMainThreadTasks();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  if (!released.isReady()) {
    std::cerr << "Export failed: a download stalled\n";
    std::error_code ignored;
    std::filesystem::remove_all(directory.parent_path(), ignored);
    std::quick_exit(1);
  }
  if (problem) std::rethrow_exception(problem);
  return meshes;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && (std::string_view(argv[1]) == "--help" || std::string_view(argv[1]) == "-h")) {
    std::cout << usage;
    return 0;
  }
  try {
    auto options = parse(argc, argv);
    const Workspace workspace(options.output);
    const auto tileDirectory = workspace.path/"tiles";
    std::filesystem::create_directory(tileDirectory);
    const auto tiles = loadTiles(options, tileDirectory);
    const auto summary = gz_cesium::writePack(tiles, options.pack, workspace.path);
    std::filesystem::remove_all(tileDirectory);
    std::filesystem::rename(workspace.path, options.output);
    std::cout << "Wrote " << options.output.string() << "\n  " << tiles.size() << " tiles, " << summary.visuals << " textured parts, "
              << summary.triangles << " triangles\n  Spawn ground is " << summary.ellipsoidHeight << " m above the WGS84 ellipsoid\n  "
              << summary.heightChecks << " height checks\n";
    if (summary.spawnAboveLowestNearby > 2.)
      std::cout << "  Check the spawn: it is " << summary.spawnAboveLowestNearby
                << " m above the lowest ground within 25 m, so it may be on a roof or a tree\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Export failed: " << gz_cesium::redact(error.what()) << '\n';
    return 1;
  }
}
