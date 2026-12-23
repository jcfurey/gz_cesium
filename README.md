# gz_cesium

Stream 3D Tiles into **Gazebo Jetty / ROS 2 Lyrical** using Cesium Native.
Selected tiles become textured Gazebo mesh entities with **the same triangles
in visuals and collisions**. Ground vehicles and sensors see the streamed
terrain, buildings and trees in one local ENU frame.

This is an early prototype. The fleet integration has been exercised with
`gz_sensors_ouster` in raycast mode, two Warthogs and two Huskies. The adapter
itself does not create lidar sensors; the example worlds contain no built-in
`gpu_lidar` sensors.

## Build

Requires the ROS 2 Lyrical / Gazebo Jetty development packages, a C++20
compiler, CMake, Ninja, Git and colcon. Stop running Cesium scenes before
installing a rebuilt plugin.

```bash
source /opt/ros/lyrical/setup.bash
tools/build_cesium_native 8
colcon build --base-paths . --packages-select gz_cesium \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ctest --test-dir build/gz_cesium --output-on-failure
```

The helper builds unmodified Apache-2.0 Cesium Native revision
`55d288611b3dd6e1acf865d030f1e9a792be1514` under `.deps/cesium`, including
its pinned private vcpkg dependencies. These dependencies are isolated from
Gazebo's shared libraries. The x64 Linux triplet pins the compiler baseline
explicitly; this avoids implicit AVX defaults breaking the pinned KTX encoder's
SSE-specific translation units on fresh Ubuntu 26.04 runners.
To reuse another build, set
`GZ_CESIUM_NATIVE_ROOT` when running the helper and configuring CMake, or pass
`-DGZ_CESIUM_NATIVE_ROOT=/absolute/dependency/root` to CMake. A package inside
`fleet_sim_ws/src/gz_cesium` also detects the workspace's `runtime/cesium`
dependency build. Source credentials and downloaded tiles are not included.

## Offline example

```bash
gz sim -r worlds/local_tiles.world
```

The authored CC0 fixture needs no token or downloads. It exercises ECEF and
node transforms, glTF up-axis conversion, textures and parent/child LOD.
Regenerate it with `python3 tools/generate_cesium_fixture.py`.

## Caltech photogrammetry

The Caltech example follows HERCULES's verified reference coverage. The ENU
origin is **34.1377301205, -118.1255725710**, at **197.1513594924 m** WGS84
ellipsoid height. It is an open staging patch about 29 m from HERCULES's
reference point, selected by dense source-height sampling. It uses only
Google Photorealistic 3D Tiles through Cesium ion asset **2275207**, with
actual 3D campus buildings and trees. No generated foliage or building
proxies are added.

```bash
export CESIUM_ION_TOKEN_FILE=/absolute/path/to/cesium-token.txt
export GZ_CESIUM_STATUS_FILE="$PWD/runtime/caltech-status.json"
gz sim -r -s --headless-rendering worlds/caltech.world
```

Credentials are read from `CESIUM_ION_TOKEN` or `CESIUM_ION_TOKEN_FILE` at
runtime. A file can contain a bare token or notes with one unique JWT. Do not
put credentials in worlds, command arguments or version control. The probe
can sample the actual source before placing vehicles:

```bash
ros2 run gz_cesium gz_cesium_probe --point 34.1377301205,-118.1255725710
```

The probe reports ellipsoid heights, sample success, geometry counts and
safe source-material metadata. It never prints signed source URLs.
Coverage is location dependent: the selected Vicksburg park patch has terrain
with tree imagery, while Caltech has volumetric buildings and trees.

## RViz meshes and source credits

With the simulator running, use separate terminals with the overlay sourced:

```bash
ros2 run gz_cesium cesium_markers.py --status "$GZ_CESIUM_STATUS_FILE"
rviz2 -d "$(ros2 pkg prefix gz_cesium)/share/gz_cesium/config/cesium.rviz"
```

The publisher sends the complete active scene on `/cesium/tiles` when a
viewer connects or a tile URI or credit changes. It removes retired markers
and preserves source credits as visible text and on
`/cesium/credits`. Use this view to display the native source attributions;
a Gazebo GUI attribution overlay is not implemented yet. Local mode uses
temporary file URIs. For a viewer on another machine, run the asset service
beside Gazebo and the marker publisher beside RViz:

```bash
# Simulator host; optionally include --session /path/to/prepared/fleet
# to export rewritten robot descriptions and their optimized meshes as well.
ros2 run gz_cesium serve_assets.py --status "$GZ_CESIUM_STATUS_FILE" --bind 0.0.0.0 --port 8899
# Viewer host, with a reachable DDS configuration/domain for live robots:
ros2 run gz_cesium cesium_markers.py --remote http://SIMULATOR:8899 \
  --cache-dir "$HOME/.cache/gz_cesium"
```

The service exports referenced assets with content hashes, gzip and ETags.
A texture change invalidates the referring Collada file even if the source
mesh did not change. The service keeps source credentials local. The viewer
verifies downloads, retains its last good scene during connection errors, and
reuses unchanged files after reconnecting. The server/client cache targets are
64/256 MiB; active resources are retained even if they exceed those targets.
The default viewer textures are capped at 512 pixels with opaque atlases encoded
as JPEG quality 90; use `serve_assets.py --texture-size 0` for original textures.
This affects viewer copies only. Geometry and simulator source assets are
preserved. Bind to a trusted interface or use an SSH tunnel; this small asset
service provides no authentication. Live ROS topics still use DDS separately.

The `--watch-pid PID` option exits the publisher when an owning viewer exits.

## Export a static world for Chrono

`gz_cesium_export` saves one site as a self-contained terrain pack. Chrono's
static world loader reads it without Gazebo, a network connection or a token.

```bash
export CESIUM_ION_TOKEN_FILE=/absolute/path/to/cesium-token.txt
ros2 run gz_cesium gz_cesium_export --origin 34.1377301205,-118.1255725710 \
  --radius 150 --output worlds/caltech
```

The pack is a square that extends `--radius` metres from the origin in each
direction. Tiles refine until their geometric error is at most `--detail`
metres, 1 by default. The ground at `--spawn EAST,NORTH` becomes z = 0, and its
ellipsoid height is recorded as the origin height. `--url` reads another tileset
instead of Cesium ion. Run `gz_cesium_export --help` for all options.

| File | Contents |
| --- | --- |
| `manifest.json` | Origin, bounds, spawn, friction, source credits, surveyed heights and SHA-256 checksums |
| `collision.obj` | One mesh with every triangle, for contacts and lidar |
| `visuals/` | The same triangles as textured OBJ, MTL and PNG files |

The export stops without writing a pack if a tile fails to download or convert,
the surface has a gap wider than about 1 m, or the mesh exceeds the 2,097,152
triangles that Chrono accepts. The dozer starts facing east. If its start slopes
more than 15% or is blocked, the error names the nearest clear spot.

The highest surface counts as ground, so a spawn can land on a flat roof or a
tree. The command warns if the spawn is more than 2 m above the lowest ground
within 25 m. Exported tiles keep their provider's terms. Check them before
storing or sharing a pack.

## Plugin configuration

See `worlds/local_tiles.world` and `worlds/caltech.world` for examples.

| Setting | Meaning |
| --- | --- |
| `latitude`, `longitude`, `height` | WGS84 ENU origin: degrees and ellipsoid metres. Match the world's `spherical_coordinates`. |
| `ion_asset_id` | Cesium ion asset, default 2275207. Up to four repeated assets are supported. |
| `tileset_url` | Direct 3D Tiles URL or local file, instead of ion. `GZ_CESIUM_TILESET_URL` overrides it. |
| `follow_model` | Repeated dynamic model names. Startup waits for all named models and three consecutive covered updates. The status field `missing_follow_models` lists absent names. By default, track every non-static model. |
| `stream_radius` | Native selection radius around vehicles, default 150 m. Bounding volumes may straddle the boundary. |
| `contact_radius` | Retain settled local contact tiles near vehicles, default 15 m. |
| `maximum_screen_space_error` | Native LOD threshold: default 4, Caltech 2. |
| `maximum_simultaneous_tile_loads` | Native loading slots, default 8, shared across configured ion layers. A smaller budget than the layer count gives each layer one slot and logs a warning. |
| `maximum_cached_bytes` | Native cache target, default 256 MiB, shared across ion layers. |
| `overlay_tileset_url` | Optional additional 3D tilesets. Each gets its own 64 MiB cache target and the configured load limit. |
| `update_interval` | Wall-clock selection period, default 0.2 seconds, including while paused. |
| `wait_for_terrain` | Pause startup until settled mesh coverage exists under every vehicle footprint. |
| `place_on_ground` | Initially add terrain height to each model's Z. Disable for pre-sampled absolute spawn poses. |

Each vehicle contributes six surrounding views and a downward contact view.
Startup requires a loaded root for every configured layer. For each followed
vehicle the plugin checks ground at the center and corners of a 2 × 1.4 m
rectangle rotated by the vehicle heading. These five samples do not guarantee
continuous support between the corners or coverage of a larger vehicle.

After selection settles, the plugin pins nearby collision tiles together
with their visuals. Additive parents coexist with their children. When a pin
prevents a coarser replacement tile from loading into Gazebo, nearby siblings
remain visible and collidable until refinement changes or the pin expires.
Conversion runs in worker threads. Gazebo creates and removes entities on its
update thread. Retired CPU meshes and
temporary DAE/PNG files are released after a grace period; the private tile
directory is removed on normal shutdown. Texture basenames are unique across
tiles and systems because Ogre caches images by basename.

JSON status is published on `/world/<world>/cesium/status` and atomically
written to `GZ_CESIUM_STATUS_FILE` (default: `status.json` inside the private
tile directory). It includes readiness, load progress, active/pinned tiles,
local geometry paths/counts, credits and preparation errors. The `origin`
object records latitude and longitude in degrees and ellipsoid height in
meters. The `world` frame uses east, north, up axes. Match this origin to the
survey before reusing geometry in another simulator. Native diagnostics
redact authentication query values and JWTs.

## Streaming illumination

The example worlds enable Ogre2 voxel cone tracing in the camera renderer and
Gazebo GUI. Both use `gz_cesium`'s render-thread controller: 128 × 128 × 64
voxels, one indirect bounce, anisotropic filtering and six cones. The scene's
ambient fill is reduced to `.18 .20 .24`, retaining the directional sun.
The GUI's **Indirect lighting** checkbox changes the sensor and GUI settings
together within their Gazebo partition. The transport services are
`/cesium/lighting/get_enabled` (Empty → Boolean) and
`/cesium/lighting/set_enabled` (Boolean → Boolean acknowledgement).

Gazebo's built-in sensor GI builds its voxel field once. Streamed geometry
requires later refreshes. The controller tracks static visual IDs, poses and
scales, so replacing tiles with the same total count also invalidates lighting.
It turns off the field when no static geometry remains.
It waits for 0.5 seconds of quiet, limits rebuilds to once every two seconds,
and refreshes within four seconds during continuous streaming. Unchanged
geometry does not trigger rebuilds. Lighting resources are released on the
rendering thread during shutdown.

Gazebo currently places SDF-static meshes in Ogre's dynamic render bucket.
The controller explicitly promotes the adapter's `cesium_tile_` hierarchy to
static render geometry; reserve that name prefix for stationary terrain.
Moving robots receive indirect light and keep direct shadows, while remaining
outside the static bounce volume. Unlit source textures retain their baked
appearance; their trees and buildings still cast shadows onto live objects.

World settings are applied to both renderers by the same helper:

```bash
python3 tools/configure_lighting.py worlds/caltech.world --resolution 128 128 64 --bounces 1
```

The `gz_cesium_lighting_system` and `CesiumLighting` GUI plugins accept
`enabled`, `resolution`, `bounce_count`, `rebuild_interval` and `settle_time`.
Resolution axes must be powers of two from 16 to 256; bounce count is 0–4.
`GZ_CESIUM_GI=off` selects a comparison baseline at startup. Sensor status is
written beside the native status as `<status-file>.lighting.json`; GUI status
can be written with `GZ_CESIUM_GUI_LIGHTING_STATUS_FILE`. Status includes
active state, geometry/built signatures, contributing visuals, rebuild counts
and timings.

The Caltech diagnostic measured indirect red radiance on a shaded neutral
receiver, checked replacement/removal refresh, and verified no repeated builds
in a settled scene. The GUI voxelized all 220 terrain primitives; its enable
state followed the sensor renderer in both directions. The shared VCT field
covers active geometry, so widely separated fleets reduce its spatial detail.
Source imagery contains baked illumination and lacks calibrated radiance or
intrinsic albedo: this improves robot/environment lighting without recovering
the original capture lighting or providing physically calibrated day/night
relighting. See the [Gazebo GI documentation](https://gazebosim.org/api/sim/10/global_illumination.html)
for the underlying techniques.

## Validation and limits

C++ cases cover ENU/node/up-axis transforms, portable textures, invalid
normals and texture coordinates, mixed refinement modes, rotated footprints,
resource-name isolation, reflected winding, malformed indices, empty tile
hierarchies, unlit material export, static pack clipping, texture orientation,
coverage and spawn checks, transient GET recovery, permanent failures
and bounded retry shutdown. Export cases cover a missing tile, a missing
tileset and a stalled provider. HTTP cases cover separate caches, warm reuse,
corrupt-transfer retries, reconnection, resource restrictions, eviction and
texture conversion. `tools/ci` builds the pinned dependency and
configures, builds, installs and tests a fresh package build; the GitHub Actions
workflow uses Ubuntu 26.04, ROS Lyrical and Gazebo Jetty.

The Caltech fleet passed driving, braking, terrain contact,
cameras, Ouster metadata/packets/clouds and 3D TF checks with about 416,000
active triangles. A separate authored 512 m course exercised all five fleet
platforms over 318 m each in 350 simulated seconds (354 wall seconds):
74 tile creations, 60 removals, 80 collected native resources and no preparation
failures. A 12-second provider outage produced 12 successful retries; a separate
viewer outage recovered while retaining its last good scene. The viewer used
6.95 MB of HTTP data, 6,707 cache hits and 120 evictions. Largest-process RSS
rose from 1,529 to 1,658 MiB and settled near that peak. This finite traversal
does not establish a hard memory bound or hours-long mission reliability.

The adapter handles triangle glTF content and base-color textures. Materials
marked `KHR_materials_unlit` use emissive texture maps with zero lit diffuse,
preserving the source photogrammetry without darkening it under Gazebo lighting.
Ordinary materials keep PBR lighting. A single primitive shares its mesh file
with the collider. Multi-primitive tiles keep separate visuals with their own
materials and one combined collider with the same triangles. The converter
uses native glTF accessors for normalized integer attributes. Missing or
invalid normals use area-weighted adjacent faces in ENU coordinates.
Raster overlays, Gaussian splats, animation and advanced material extensions
are not implemented. Photogrammetry can have coarse or missing surfaces under
foliage and around narrow passages; inspect the source before placing robots.

Transient GET transport errors, HTTP 408/429 and 5xx responses retry up to
eight attempts, using backoff from 0.5 seconds capped at eight seconds. Other
HTTP responses and mutation requests are not replayed. Queued retries are
cancelled on shutdown. Longer outages can exhaust this budget; retained contact
geometry does not provide coverage in unloaded regions. Status includes
request/retry/failure counts, native cache bytes and retired/collected resources.

The native cache target does not bound total RSS: pinned contact geometry,
exported images, physics, sensor mirrors and renderer caches are additional.
Hours-long traversals and total renderer-cache growth still need testing. Source
imagery retains its provider terms and is not covered by this package's
Apache-2.0 license; only the authored fixture is CC0.
