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
- `simulation/` portable fixed-step actor movement, linked against `ecm` only.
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

### Preprocess walkable surfaces once

`ecm::prepare(physicalMesh, settings, areas)` performs the expensive triangle
voxelization and walkable-floor analysis once. It retains all standable surfaces,
including disconnected floors and ground beneath platforms, their heights and
valid neighbor connections, plus sparse lists of covered cells for each
area. Marker triangles are associated with the nearest physical surface in height
within their horizontal footprints, so an upper-floor marker does not also mark
the ground below. Every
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

### Multiple floors and stairs

Walkable surfaces are partitioned into planar navigation layers, with at most one
surface per horizontal cell in each layer. Layers can contain varying elevations:
stairs and ramps need no authored floor IDs. Neighbor connections require the
configured step height and actor headroom, and remain available when connected
surfaces occupy different layers. Unconnected stacked floors remain separate.

Components that connect to nothing else are kept only if their area reaches
`BuildSettings::minIslandArea` (10 m² by default); the largest component is always
kept. This drops table tops, pillar caps and the inside of small closed shells while
retaining e.g. elevator-only floors. Larger hollow shells still produce an
inaccessible interior floor. Set it to 0 to keep every walkable surface.

Each layer's ECM is built on a *chart*: the layer plus an overlap band of up to
`BuildSettings::layerOverlap` (3 m) across its seams onto connected surfaces of
other layers. A seam is therefore never a wall inside the overlap.

`Map::layers` contains the individual chart ECMs for a multi-layer map; it is empty
for the usual single-layer case. The top-level vertex, edge and boundary vectors
concatenate the chart ECMs for existing overlay consumers, so overlaps appear in
two charts. `BuildStats::layerCount`
counts navigation layers and `portalCount` counts traversable cell-neighbor links
between them. Layer IDs remain stable across area-permission variants.

Queries select the closest physical surface to each endpoint's height before
applying permissions. A forbidden upper-floor endpoint cannot fall through to an
allowed lower floor. Picking returns the nearest positive ray hit across all
retained surfaces, so ground and platform can both be selected from suitable views.

Routes between layers change charts at *transfer points*: positions in a chart
overlap with the most clearance in both charts (one per connection, or one every
few meters along a long seam). A query searches the endpoints' chart medial axes
together with precomputed axis distances between transfer points, then builds
each leg with the ordinary single-chart ECM query. Every leg is a medial-axis path
(or a smoothed one, with the same Corridor/NeighborAverage settings), and legs
join at transfer points. A transfer point is usable only by actors no wider than
its clearance, so `layerOverlap` should exceed about twice the largest actor
radius that must change layers. Layer-changing routes publish no axis attachment
indices (`startOnAxisIndex` and `goalOnAxisIndex` are `std::size_t(-1)`); their
retractions describe the first and last leg.

Map construction prepares the transfer graph for `BuildSettings::actorRadius`.
Before spawning actors of other sizes, call `ecm::preparePathQueries(map, radius)`
for each distinct radius, in meters, during setup or on a loading worker. Actors
with the same radius share that preparation; they do not share path results.
An unprepared radius is built synchronously on its first query. The cache uses
exact radii and keeps each preparation for the map's lifetime, so prefer shared
actor size classes when planning memory use. Map copies share the cache, and
concurrent queries use separate scratch state. Single-layer ECM queries need no
additional radius preparation.

`scenes/stairs.usdc` exercises a platform reached by stairs above the ground floor.
Check routes up and down the stairs, and select overlapping ground/platform
positions to verify that identical horizontal coordinates remain distinct.

`scenes/twoFloorWarehouse.usda` (Z-up, meters) is a 40 x 24 m hall with a full-width
upper floor at 4 m over its north half (y 12-24, guard rails along the open edge),
reached by two straight stairs at the west (x 2-4) and east (x 36-38) ends. Racks
stand on both floors; those under the upper floor lack headroom on top, and the
others have tops smaller than `minIslandArea`, so neither becomes a walkable island.
A loading door in the west wall leads to an outdoor apron. Area 1 marks the ground
in front of the east stair and area 2 the west stair. Routes take the nearer stair;
forbidding one area reroutes over the other stair, and forbidding both disconnects
the floors. Stacked test endpoints: `(10, 16.3, 0)` below and `(10, 17.6, 4)` above.

#### Known limitations

- **Voxel validation:** explicit voxel validation of accepted routes was removed;
  routes are now checked against chart contours. Tight landings, thin walls and
  overlapping floors need strong regression coverage to catch geometric shortcuts
  or invalid connections.
- **Memory and cache growth:** dense per-layer grids and allocation-heavy column
  and neighbor lists remain. The radius cache uses exact `double` keys, retains
  preparations for the map's lifetime and has no eviction policy. Memory use can
  grow substantially with scene size, layer count and many distinct actor radii.
- **Hollow shells:** an unconnected component of at least `minIslandArea` is kept
  even when it is the inaccessible inside of a closed mesh (e.g. the 60 m² interior
  of the hollow platform in the ramp test). The heightfield ignores triangle facing,
  so inside and outside cannot be told apart reliably.
- **Bends at transfer points:** with `smooth = true`, each leg of a layer-changing
  route is smoothed on its own chart, so the route can bend at the transfer point
  where two legs join.
- **Actor radius:** a transfer point is usable only by actors whose radius fits its
  clearance in both charts. That clearance is bounded by about half of
  `layerOverlap`, so actors wider than that cannot change layers.
- **Transfer spacing:** along a long seam, transfer points are about 2 m apart (more
  where clearance is larger), so a route crossing the seam may detour sideways by up
  to about half that spacing.
- **Leg cost estimates:** the search ranks legs using sampled axis clearances. If a
  leg's exact ECM path then fails, that leg is excluded and the search repeats (up
  to 16 times) before the query returns `false`.
- **Duplicated overlays:** the top-level `Map` vertices, edges and boundaries
  concatenate the chart ECMs, so the viewer draws overlap regions once per chart.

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

### Medial-axis and smooth corridor paths

`ecm::findPath(map, A, B, path, settings)` is controller independent and follows
sections 3-4 of `references/ECM.pdf`. It finds A's nearest boundary point, extends
the ray from that boundary point through A to its first medial-axis intersection
A', and does the same for B to obtain B'. It then uses A* to find the shortest
sampled-axis route between A' and B'. The result is A -> A' -> medial axis -> B' -> B.
This retraction is different from snapping to the nearest point on the axis.
This axis mode remains available for inspecting the underlying route. Smooth mode
then shortens and rounds it inside a clearance corridor, independently of terrain
triangles.

```cpp
ecm::Path path;
ecm::PathSettings query;
query.sampleSpacing = 0.1; // maximum output segment length in meters
query.actorRadius = 0.3;   // horizontal clearance in meters; default zero plans for a point
query.smooth = true;       // false (API default) retains the medial-axis route
query.wallClearance = 0.3; // preferred additional distance from walls, in meters
query.turnRadius = 0.75;   // maximum corner trim distance, in meters; zero disables rounding
// Alternative: apply neighbor averaging directly to the original axis route.
// query.smoothingMethod = ecm::SmoothingMethod::NeighborAverage;
// query.averagingSpacing = 0.25; // approximately uniform initial spacing, in meters
// query.averagingIterations = 20;
// query.averagingRelaxation = 1.8; // supports (0,2], including 2.0 with backtracking
if (ecm::findPath(map, start, goal, path, query))
{
    // path.points are world-space positions in stage units; path.length is in meters.
    // ECM routes retain retractions even when smoothing bypasses them.
    // Check edge != uint32_t(-1): coincident endpoints have no retractions.
    auto APrime = path.startRetraction.position;
    auto BPrime = path.goalRetraction.position;
}
```

Endpoints must be inside the selected map's free space and satisfy the requested
radius. They are vertically projected onto the physical surface nearest their
input height. Outside/forbidden
endpoints, insufficient clearance, and disconnected components return `false` and
clear the output. Attachments can lie inside an edge or at a graph junction; queries
on the same edge use its usable interval instead of requiring its wall endpoint
to have clearance. All complete route segments and endpoint connections are checked
against boundary segments, independently of the requested output spacing.

In axis mode, sampling preserves axis bends and both attachment points, so samples do not skip
across corners. Connectors follow the retained floor heights. The graph itself is
the builder's existing sampled approximation: smaller output spacing densifies it
without changing the underlying curve approximation. `PathSettings::maxPoints`
defaults to one million and raises `std::length_error` if sampling exceeds that
budget (including intermediate corridor/rounding samples); invalid settings raise `std::invalid_argument`. Coincident projected
endpoints on the same surface return one point and zero length without computing retractions.

Smooth mode uses the empty-disk interpretation of ECM's nearest-obstacle spokes.
Along the axis route and its endpoint connectors, the boundary index evaluates
empty disks, whose radii are reduced by the actor radius and preferred wall margin.
Shortcuts replace intervals of the original route only when their entire length
is covered by that interval's disk union and passes boundary clearance checks.
Coverage is checked analytically using segment/circle intersection intervals;
overlapping disks are not treated as ordered funnel portals. Each shortcut
removes length from the original route. The preferred margin is reduced near endpoints and tight
passages to keep the disk chain connected, while the actor radius remains mandatory.
If disks cannot overlap, the already checked original route bridges the gap.

Quadratic corner arcs blend the resulting straight segments, with their trim
distance reduced when a collision or disk-corridor coverage check fails. Every emitted segment respects
the actor radius, even at coarse output spacing; difficult bends can remain sharp
when there is no room to round them. The path follows the prepared floor heights.
Smoothed paths need not visit A'/B': their retractions are metadata, and
`startOnAxisIndex` / `goalOnAxisIndex` are both `std::size_t(-1)`.

This is a conservative sampled approximation of the clearance-corridor approach
in [Geraerts, *Planning Short Paths with Clearance using Explicit Corridors* (2010)](https://webspace.science.uu.nl/~gerae101/pdf/ecm.pdf),
Sections III-V. It uses disk-union shortcuts and collision-checked geometric rounding,
rather than the paper's exact circular-arc funnel and force-based Indicative Route
Method. It requires neither a terrain triangulation nor a movement controller,
and does not claim a globally shortest path or a particular turning radius.

As an independent alternative, `SmoothingMethod::NeighborAverage` starts with
the original axis route and resamples it at `averagingSpacing` (default 0.25 m).
Original corner points are retained wherever uniform resampling would violate
clearance. Each interior point then moves toward its neighbors' midpoint:
`p += averagingRelaxation * ((previous + next) / 2 - p)`. Endpoints stay fixed.
Updates are sequential, with sweep direction alternating each iteration.
`averagingIterations` defaults to 20 (allowed range 0..10000), with relaxation 1.8; zero performs
only the initial resampling. It can stop early when movements become negligible.

Every move checks both complete adjacent segments and the moved point's travel
against the map boundary. It preserves the desired wall margin wherever the
existing local segments have it, and otherwise preserves their available clearance
without reducing the actor radius. Failed steps are halved. Steps must also shorten
the local polyline, so relaxation 2.0 is reduced when reflection would oscillate.
This mode does not run corridor shortcuts or corner rounding; `turnRadius` applies
only to the corridor method. Smaller averaging spacing generally needs more
iterations to smooth the same bend. Output spacing and floor projection apply
to both methods.

#### Warehouse smoothing comparison (2026-12-02)

Release CPU measurements on an Intel Core i7-13700KF, using
`scenes/warehouseNoRoof.usd` with its ECM already built. A double sweep of the
clearance-filtered graph selected a long route from
`(2.407386077, -19.589458634, 0.000004590)` to
`(-29.063715811, 35.444820589, -0.000001681)` in world/stage units.
Both methods used actor radius 0.3 m, preferred extra clearance 0.3 m and output
spacing 0.1 m. Corridor corner trim was 0.75 m; averaging used spacing 0.25 m,
20 iterations and relaxation 1.8. Each method had two warmups followed by
21 measured queries, with execution order rotated between repetitions.

| Method | Path length | Median whole query | Median smoothing stage | 95th percentile query |
| --- | ---: | ---: | ---: | ---: |
| Original medial axis | 129.66 m | 3.79 ms | — | 4.38 ms |
| Corridor shortcuts + rounding | 119.44 m | 7.87 ms | 4.20 ms | 8.44 ms |
| Neighbor averaging | 117.96 m | 359.66 ms | 355.82 ms | 368.64 ms |

Temporary timing instrumentation separated the common route construction from
the smoothing stage; scene loading and ECM construction are excluded. Averaging
was about 1.2% shorter but about 46 times slower for the complete query on this
route. One measured averaging query used 529 control points and spent 33 ms in
initial resampling and 323 ms in the constrained iterations. The largest angle
between adjacent returned horizontal segments was 2.28 degrees for corridor
rounding versus 22.12 degrees for averaging: after 20 passes, averaging can still
retain kinks where moves are constrained. This is one route on one machine,
not a general performance bound; repeated clearance queries dominate the
current averaging implementation rather than the midpoint arithmetic.

`ecm::retractPoint` exposes endpoint retraction separately. The initial implementation
scans the boundary and sampled axis for retraction; it does not yet implement the
paper's logarithmic ECM-cell point-location structure. Paths follow geometric
length, with no positive area-cost weighting, moving obstacles, other actors,
previous-path hints, or additional per-query height profiles. Forbidden areas are
already represented by the selected map.

In the viewer, expand **Path A to B** after creating the ECM. Enter start and goal
coordinates in world/stage units and set **Path spacing (m)**. **Find path** updates
the route, and **Show path** controls its overlay. **Smooth path** is
enabled by default and draws the entire path green. **Smoothing method** selects
**Corridor shortcuts** (the default) or **Neighbor averaging**. The latter exposes
**Averaging spacing (m)**, **Relaxation**, and **Averaging iterations** for comparison.
**Extra wall clearance (m)**
sets the preferred margin beyond the actor radius; **Corner trim (m)** controls
rounding. Disable smoothing to compare with the original route: green for A -> A',
yellow along the medial axis, and red for B' -> B. A first pair of endpoints is initialized
automatically; changing permissions or radius recomputes the query on the current
map. No valid route is drawn while the requested ECM is pending.

For debugging, **Shift + left click** in the terrain viewport alternates between
setting the start and goal (start, goal, start, ...). Each terrain hit updates a
green start or red goal marker and recomputes the path automatically. The panel
shows which endpoint the next click will set. Misses and clicks on the UI do not
advance the sequence; clearing the ECM or loading a scene resets it to start.
Picking uses all prepared physical surface heights, including overlapping floors,
slopes and holes, rather than a flat plane. It ignores area-marker meshes and debug overlays;
a forbidden location can still be marked, in which case the path query reports
no route. Create the ECM first to prepare the terrain for picking.

### Single actor simulation

After creating an ECM and finding a valid **Path A to B**, expand **Actor
simulation** and select **Spawn / restart actor**, then **Play**. The actor is a
blue capsule whose radius and total height use the navigation settings. Walking
speed and acceleration take effect on the next spawn. **Pause**, **Single step**,
**Reset** (paused at the start), and **Remove actor** support inspection. Changing
the route, radius, permissions, preparation, or scene removes the current actor;
spawn again after the new route is ready.

`crowdSim_viewer.exe scenes/stairs.usdc --actor` creates navigation and spawns a
paused capsule on the initial route automatically; select **Play** to move it.

The portable `crowdsim::simulation` target in `simulation/` owns movement and
fixed 60 Hz ticks, independently of USD, rendering, and the wall clock. It follows
the horizontal geometry of an already radius-checked `ecm::Path`, accelerates to
the preferred speed, brakes near the goal, consumes multiple route segments per
tick when needed, and stops on arrival. Frame catch-up is capped at 0.25 seconds
to avoid long stalls causing unbounded simulation work. Spawn and reset pause.

`ecm::GroundQuery` retains the prepared physical floor topology and the map's
forbidden surfaces. Initial placement selects the nearest physical height before
checking permission. Movement traces every crossed grid column through physical
neighbor connections, including across chart seams; it never reselects a floor
by proximity each frame. Target elevation is ignored during movement. A capsule's
feet therefore follow the retained stair tread heights even when its ECM route
contains a straight incline. Invalid or ambiguous connections stop the actor and
report **Blocked**, rather than falling back to another floor. Grounding uses the
prepared grid resolution (which can grow with the cell budget), not exact mesh
contact, and step changes in height are immediate.

This milestone supplies kinematic route following, not a physics character
controller: no capsule sweeps against triangles, gravity, actor avoidance, foot
animation, or dynamic obstacles. GroundQuery itself checks center movement and
permissions, not radius clearance; callers must follow a route planned for the
same map and actor radius. Rendered actor geometry lives under the viewer's
excluded root and is created once per spawn/size change, with transform updates
during movement. The debug ECM overlay is not rebuilt for actor animation.

### Profiling

```bat
build.bat -DCROWDSIM_BUILD_PROFILER=ON
build\Release\ecm_profile.exe scenes\warehouseNoRoof.usd 5
build\Release\ecm_profile.exe scenes\stairs.usdc 5 --area-variants
build\Release\ecm_profile.exe scenes\stairs.usdc 1 --multifloor-check
build\Release\ecm_profile.exe scenes\stairs.usdc 1 --path-profile 5.057426 -3.114924 .039915 5.057426 -3.114924 3.614216 --path-batch 100
build\Release\ecm_profile.exe scenes\twoFloorWarehouse.usda 1 --multifloor-check
build\Release\ecm_profile.exe scenes\twoFloorWarehouse.usda 1 --path-profile 10 16.3 0 10 17.6 4 --path-batch 100
```

The CPU-only profiler separates scene loading/extraction, voxelization, floor
analysis, boundary extraction, Voronoi construction, medial-axis extraction and
graph conversion. `--area-variants` prepares the scene once and measures cache
misses and hits with different positive weights. Only this explicit profiling mode
enumerates all combinations, and it is limited to eight areas; production caching
is always lazy. Each repeat uses a fresh cache against the same prepared floor.
`--multifloor-check` requires multiple navigation layers and verifies routes in
both directions between overlapping surfaces with actor headroom between them.
It prints the selected endpoints and route lengths. Cached-boundary profiling
constructs each layer separately before combining counts.

`--path-profile` accepts six world-space endpoint coordinates and times path queries
separately from loading and map construction. `--path-batch 100` tests 100 distinct
endpoint pairs and reports total, median, p95 and worst query times. The batch
covers axis and corridor modes in both directions; `--path-average` also includes
neighbor averaging, which is more expensive. The viewer displays query time next
to path length and sample count.

The warehouse baseline (Release, 5 cm cells, 30.96 million triangles) took roughly
5.3-9.8 seconds per full build across two profiling batches, with about 88% spent
on voxelization. Boundary extraction took 26-41 ms, and Voronoi plus medial-axis
extraction took 26-38 ms. These measurements motivate retaining the floor grid
and building permission variants on a worker; they are not a frame-time guarantee.
`PreparedScene::stats()` reports one-time voxel/floor/area costs, while a prepared
variant's `Map::stats` reports mask/boundary/Voronoi/graph costs with preprocessing
times set to zero.

With chart overlaps and transfer points, the stairs scene took about 45-60 ms to
prepare and build, including the default-radius transfer graph. A batch of 100
distinct ground-to-platform queries took about 8 ms in axis mode and 35 ms with
corridor smoothing (medians 0.075 ms and 0.33 ms). The warehouse full build took
about 6.9 seconds (5 layers, 432 transfer points; the transfer graph about 0.15 s),
and 100 ground-to-upper-floor queries had medians of 3.6 ms in axis mode and 5.3 ms
with corridor smoothing. The earlier voxel-roadmap design took 415 ms (stairs) and
23.3 s (warehouse) to build. Radius preparations consume memory per distinct radius,
so warm shared actor size classes during scene setup. These are development-machine
measurements, not frame-time guarantees.
