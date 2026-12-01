# crowdSim

A Windows USD viewer (ovstage, ovrtx, GLFW, ImGui) with an Explicit Corridor Map (ECM) / medial-axis navigation prototype. The ECM method is described in `references/ECM.pdf`.

## Requirements

Windows x64, Visual Studio with **Desktop development with C++** and **C++ CMake tools for Windows**, Git LFS, and an NVIDIA RTX GPU/driver compatible with the pinned ovrtx SDK.

## Build and run

```bat
git lfs install
git clone https://github.com/matthiasm-nvidia/crowdSim.git
cd crowdSim
setup_deps.bat
build.bat
run.bat
```

- `setup_deps.bat` downloads the ovstage and ovrtx SDKs pinned in `dependencies.json`, verifies their SHA-256 hashes and installs them under `deps/` (not committed). `-CacheDirectory <dir>` reuses already-downloaded ZIPs.
- `build.bat` finds Visual Studio, and builds Debug and Release with its bundled CMake and Ninja.
- `run.bat` starts the Release viewer (`build\Release\crowdSim_viewer.exe`); arguments are forwarded.

The build records absolute paths, so after moving or renaming the checkout delete `build/` and run `build.bat` again.

## Layout

- `ecm/` ECM and medial-axis library and its tests. Plain C++17 with no USD or SDK dependency; its Voronoi headers are vendored in `ecm/third_party/`.
- `ecm_ovstage/` adapter between ovstage stages and `ecm`: scene triangles in, overlay layers out, plus small ovstage helpers. Uses ovstage only, never ovrtx.
- `src/viewer/` the RTX viewer (GLFW, ImGui, ovrtx)
- `scenes/` example scenes; `warehouseNoRoof.usd` (221 MB) is stored with Git LFS
- `resources/` fonts copied next to the executable
- `third_party/` vendored sources, see `third_party/PROVENANCE.md`

## Using the libraries in another project

`ecm` and `ecm_ovstage` are meant to be reused, typically by adding this repository as a git submodule and the libraries with `add_subdirectory`:

```cmake
find_package(ovstage CONFIG REQUIRED)    # the host's own ovstage SDK
add_subdirectory(crowdSim/ecm_ovstage)   # also adds crowdSim/ecm unless ecm::ecm already exists
target_link_libraries(myApp PRIVATE ecm_ovstage::ecm_ovstage)
```

- Projects without USD add only `crowdSim/ecm` and link `ecm::ecm`.
- `ecm_ovstage` links `ovstage::ovstage_static` by default. Set `ECM_OVSTAGE_TARGET` to the ovstage target your app links, so there is one copy of the SDK.
- The host owns the stage. Adapter functions read or write at an ordinal the host passes in; the host then seals that ordinal, computes the hierarchy and updates its renderer, as `src/viewer/RtxView.cpp` does.
- The libraries print nothing. `prepare` and synchronous `build` start no threads; the optional `MapCache` owns one worker. Invalid input throws exceptions, and asynchronous build failures are delivered through the returned future.
- `ecm` builds on its own on any platform: `cmake -S ecm -B build-ecm`, which also builds its tests (`ECM_BUILD_TESTS`). In this repository, `-DCROWDSIM_BUILD_VIEWER=OFF` builds only the portable libraries, without the SDKs.

## Area handling

A mesh with an integer `areaNr` (or Blender's `userProperties:areaNr` on the mesh
or the closest marked parent Xform) is an area marker. Marker meshes are excluded
from physical geometry, including hidden/guide markers. IDs may be sparse; repeated
IDs identify parts of the same logical area. The stage adapter returns their IDs
and world-space meshes in `StageTriangles::areas`.

Each actor supplies one finite weight per logical area: exactly `-1` forbids entry,
and any value `>= 1` allows entry with that traversal cost. All other values,
including zero, NaN and infinity, are rejected. Weight vectors follow the sorted,
unique IDs returned by `PreparedScene::areaNumbers()`; IDs are not vector indices.

### Preprocess the floor once

`ecm::prepare(physicalMesh, settings, areas)` performs the expensive triangle
voxelization and walkable-floor analysis once. It retains the selected floor's
heights and physical walkability, plus sparse lists of covered cells for each
area. Marker triangles are projected onto this floor's horizontal plane. Every
cell touching a footprint is included conservatively, even for subcell-width
markers. Overlaps retain membership in each area, and repeated IDs are combined.
The preparation is immutable and can be shared by worker threads.

### Construct only the permission combinations in use

An ECM depends on which areas are forbidden, not on the magnitudes of positive
weights. For example, `[-1, 1]` and `[-1, 8]` share the same ECM.

For a new forbidden-area set, construction copies the physical walkability mask,
blocks the covered cells of each forbidden area, extracts and simplifies the
resulting boundary, and builds the segment Voronoi diagram and annotated ECM.
Voxelization, floor analysis and area rasterization are not repeated. Boundaries
between adjacent or overlapping forbidden areas disappear naturally in the mask.
All remaining floor components are retained when an area divides the floor; a
completely blocked floor produces a valid empty map. Clearance and closest-obstacle
annotations include the forbidden-area boundaries. If an ordinary simplification
shortcut would expose a forbidden cell, an outward-only simplifier removes the
staircase by expanding the blocked region instead. Area contours use at most one
grid-cell diagonal of simplification tolerance (about 7 cm at 5 cm cells); physical
ECMs without forbidden areas retain the original one-cell tolerance. Narrow or
intersecting features fall back to finer contours. Actor radius does not change
the graph geometry.

`ecm::MapCache` creates one worker and caches only requested forbidden sets. Requests
for the same set, including requests made while construction is pending, share a
future and the same immutable map. Different positive costs share that result.
It does not eagerly construct the `2^n` possible combinations. Results remain in
memory until the cache is destroyed.

```cpp
// Preprocessing belongs in scene setup, before simulation starts.
auto prepared = ecm::prepare(physicalMesh, settings, areas);
ecm::MapCache cache(prepared);

// One weight per prepared.areaNumbers(), for example IDs {1, 2}.
std::vector<double> actorWeights{-1, 3};
auto pending = cache.request(actorWeights); // queues a miss; reuses an existing entry

// Poll during simulation; do not wait on an unfinished future in the update loop.
if (pending.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
{
    std::shared_ptr<const ecm::Map> map = pending.get();
    // Assign the ready map to this actor; an empty map has no navigable corridors.
}
```

An actor whose requested map is not ready must wait for it before navigation;
an all-allowed map is not a safe fallback for forbidden areas. Exceptions from a
worker build are rethrown by `get()`. Destroying the cache cancels queued builds
(their futures report broken promises) and waits for the current build to finish.
Retain the cache across updates rather than constructing it each frame.

For an explicit synchronous variant, use `ecm::build(prepared, actorWeights)`.
The original `ecm::build(physicalMesh, settings, areas)` convenience call still
preprocesses and constructs an all-allowed map. Maps retain the source markers in
`Map::areas` and the selected forbidden IDs in `Map::forbiddenAreas`.

Positive weights are validated but do not affect ECM construction. The caller
keeps the complete actor weight vector for a future weighted A* traversal-cost
calculation. The initial path query below searches by geometric length only.

Recreate the preparation and its cache when physical geometry, area markers,
actor height, slope, step, cell size/budget, up axis or scene units change. Actors
with different floor-analysis settings need separate preparations. Radius changes
can reuse the geometry; apply the actor's radius when testing corridor clearance.

### Viewer and example scene

Open `scenes/stairs.usdc` and click **Create ECM**. It contains area IDs 1 and 2.
Initial preparation runs through the existing busy dialog. **Area 1 allowed** and
**Area 2 allowed** request the four possible variants on demand. Cache misses build
in the background while the viewer continues rendering; the old graph is hidden
until the requested graph is ready. Returning to a previous permission set reuses
its cached ECM. The panel displays the number of cached/pending variants and
separates preprocessing costs from variant costs.

**Show area meshes** restores marker geometry for inspection. Changing floor-analysis
settings rebuilds the preparation and cache; radius changes update only the display.
**Create ECM** explicitly rebuilds the preparation, and **Clear ECM** releases it.

### Initial medial-axis paths

`ecm::findPath(map, A, B, path, settings)` is controller independent and follows
sections 3-4 of `references/ECM.pdf`. It finds A's nearest boundary point, extends
the ray from that boundary point through A to its first medial-axis intersection
A', and does the same for B to obtain B'. It then uses A* to find the shortest
sampled-axis route between A' and B'. The result is A -> A' -> medial axis -> B' -> B.
This retraction is different from snapping to the nearest point on the axis.
There is no triangle traversal or corridor-straightening stage.

```cpp
ecm::Path path;
ecm::PathSettings query;
query.sampleSpacing = 0.1; // maximum output segment length in meters
query.actorRadius = 0.3;   // horizontal clearance in meters; default zero plans for a point
if (ecm::findPath(map, start, goal, path, query))
{
    // path.points are world-space positions in stage units; path.length is in meters.
    // These indices preserve A' and B' in the sampled output.
    auto APrime = path.points[path.startOnAxisIndex];
    auto BPrime = path.points[path.goalOnAxisIndex];
}
```

Endpoints must be inside the selected map's free space and satisfy the requested
radius. They are vertically projected onto its prepared floor. Outside/forbidden
endpoints, insufficient clearance, and disconnected components return `false` and
clear the output. Attachments can lie inside an edge or at a graph junction; queries
on the same edge use its usable interval instead of requiring its wall endpoint
to have clearance. All complete route segments and endpoint connections are checked
against boundary segments, independently of the requested output spacing.

Sampling preserves axis bends and both attachment points, so samples do not skip
across corners. Connectors follow the retained floor heights. The graph itself is
the builder's existing sampled approximation: smaller output spacing densifies it
without changing the underlying curve approximation. `PathSettings::maxPoints`
defaults to one million and raises `std::length_error` if sampling exceeds that
budget; invalid settings raise `std::invalid_argument`. Coincident projected
endpoints return one point and zero length without computing retractions.

`ecm::retractPoint` exposes endpoint retraction separately. The initial implementation
scans the boundary and sampled axis for retraction; it does not yet implement the
paper's logarithmic ECM-cell point-location structure. Paths follow geometric
length, with no positive area-cost weighting, moving obstacles, other actors,
previous-path hints, or additional per-query height profiles. Forbidden areas are
already represented by the selected map. This is a medial-axis route rather than
a globally shortest or smoothed free-space path.

In the viewer, expand **Path A to B** after creating the ECM. Enter start and goal
coordinates in world/stage units and set **Path spacing (m)**. **Find path** updates
the route, and **Show path** controls its overlay: green for A -> A', yellow along
the medial axis, and red for B' -> B. A first pair of endpoints is initialized
automatically; changing permissions or radius recomputes the query on the current
map. No valid route is drawn while the requested ECM is pending.

For debugging, **Shift + left click** in the terrain viewport alternates between
setting the start and goal (start, goal, start, ...). Each terrain hit updates a
green start or red goal marker and recomputes the path automatically. The panel
shows which endpoint the next click will set. Misses and clicks on the UI do not
advance the sequence; clearing the ECM or loading a scene resets it to start.
Picking uses the prepared physical floor's cell heights, including slopes and
holes, rather than a flat plane. It ignores area-marker meshes and debug overlays;
a forbidden location can still be marked, in which case the path query reports
no route. Create the ECM first to prepare the terrain for picking.

### Profiling

```bat
build.bat -DCROWDSIM_BUILD_PROFILER=ON
build\Release\ecm_profile.exe scenes\warehouseNoRoof.usd 5
build\Release\ecm_profile.exe scenes\stairs.usdc 5 --area-variants
```

The CPU-only profiler separates scene loading/extraction, voxelization, floor
analysis, boundary extraction, Voronoi construction, medial-axis extraction and
graph conversion. `--area-variants` prepares the scene once and measures cache
misses and hits with different positive weights. Only this explicit profiling mode
enumerates all combinations, and it is limited to eight areas; production caching
is always lazy. Each repeat uses a fresh cache against the same prepared floor.

The warehouse baseline (Release, 5 cm cells, 30.96 million triangles) took roughly
5.3-9.8 seconds per full build across two profiling batches, with about 88% spent
on voxelization. Boundary extraction took 26-41 ms, and Voronoi plus medial-axis
extraction took 26-38 ms. These measurements motivate retaining the floor grid
and building permission variants on a worker; they are not a frame-time guarantee.
`PreparedScene::stats()` reports one-time voxel/floor/area costs, while a prepared
variant's `Map::stats` reports mask/boundary/Voronoi/graph costs with preprocessing
times set to zero.

On `stairs.usdc`, the prepared floor and two area masks took about 12 ms. Across
five Release repeats, the four permission variants took about 1.7-3.2 ms on a cache
miss; repeated requests with different positive costs reused the same map in about
0.001 ms. On the warehouse, the new prepared-floor path took 89-99 ms per miss
(including boundary extraction and graph conversion), versus seconds for a full
rebuild. These are measurements on the development machine, not timing guarantees.
