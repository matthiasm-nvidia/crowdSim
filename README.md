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

### Movie recording

Use **Record movie** in the Scene panel, choose an MP4 destination, and select
**Stop recording** to finalize it. The status shows recorded duration and the saved
filename. Recording captures the rendered viewport, including visible actors and
ECM overlays, without the sidebar or audio. FFmpeg (`ffmpeg.exe`) must be on PATH;
no FFmpeg SDK is needed to build the viewer.

Movies use H.264 at 30 FPS. While recording, actor simulation advances by a fixed
1/30 second per captured frame, preserving playback speed even when rendering or
encoding takes longer. Normal interactive timing resumes after recording stops.
Resizing the viewport, opening another scene, rebuilding/clearing the ECM, or closing
the viewer finalizes the current recording. Encoding failures are reported.

For an automatic recording (300 frames = 10 seconds of playback):

```bat
build\Release\crowdSim_viewer.exe scenes\warehouseNoRoof.usd --actors 200 --record out\crowd.mp4 --record-frames 300
```

The output directory must exist; command-line recording replaces an existing output
file. `--record` waits for loading, requested navigation
and actor spawning before starting; `--record-frames N` finalizes the movie and
exits after N frames. Without a frame limit, recording continues until stopped.

### Crowd simulation

After creating an ECM, expand **Actor simulation**, enter an **Actor count** from
1 to 1000, and select **Spawn actors**. This replaces the previous batch and starts
it automatically. The panel contains only the count and spawn button. The preview
path is independent of random spawning.

Starts and goals are sampled randomly from permitted physical floor cells, including
stacked floors, and checked for radius clearance. Starts cannot overlap other actors.
Actors use the current navigation radius, height and permission map, with the default
walking speed of 1.4 m/s and acceleration of 2 m/s². If bounded placement cannot fit
the full count, the smaller safe batch is spawned and a message reports its size.
Random goals additionally require obstacle clearance of `max(1.25 m, 3 * radius +
0.2 m)`, leaving room to pass a stopped actor. This keeps goals out of narrow
corridors and the warehouse's 2 m-wide stairs. Spawn positions and routes can still
use those passages. If no sufficiently open goal is found, spawning reports an
error instead of falling back to a narrow stopping point. Explicit destinations
assigned through the library API retain the normal actor-radius requirement.
Random goals are also spaced by the two actor radii, both arrival tolerances and
a 10 cm margin, so completing one route does not occupy another actor's goal.
Unreachable random goals are resampled through the normal path queue and wait for
the same staggered retry cooldown as other failed routes; they do not
trigger a batch of synchronous path queries. Actors turn green within 10 cm
of their goals (3D feet distance on a connected floor). An arrived actor can step
aside for traffic, turning blue while outside that tolerance, then return to its
original goal when the way is clear.
Spawn again to replace the group with new random positions and goals.

Changing preview endpoints, radius, or permissions leaves existing actors running
on their own profiles. Rebuilding physical preparation, clearing navigation, or
loading another scene clears actors. `crowdSim_viewer.exe scenes/stairs.usdc --actor`
creates navigation and starts one random actor automatically; `--crowd` starts 100.
`--actors N` starts an explicit batch of 1..1000 actors.

The portable `crowdsim::simulation` target owns fixed 60 Hz ticks independently
of USD, rendering and the wall clock. `crowdsim::Crowd` shares immutable maps and
grounding indices between actors with the same profile, while each actor owns its
route, destination and progress. Maps must originate from the same PreparedScene;
permission variants are supported. Initial routes and replans use a queue limited
to two queries per tick, served in rotation so retrying actors cannot starve new
requests. Radius preparations are warmed when adding a new size.
The earlier single-route `crowdsim::Simulation` remains available separately.
`Crowd::addRandom` accepts a seed for repeatable scenarios and returns the number
placed. The floor query lazily caches permitted surface IDs for uniform proposals,
so small permission regions are not lost in sampling of the whole physical scene.

A three-dimensional spatial hash finds nearby actors. Physical surface connectivity
and vertical body overlap distinguish stacked floors while preserving interactions
on stairs and across chart seams. Local avoidance samples acceleration-limited
velocities and predicts nearby collisions over 1.5 seconds. Oncoming actors favor
passing on their own right, with the correct handedness for both Y-up and Z-up
scenes. Following and stationary obstacles can be passed on the available side.
Candidate velocities are scored before grounding; only candidates that can improve
the best valid choice need a floor/clearance query. The scoring and chosen velocity
are unchanged by this ordering.
Lower IDs take 10% of pairwise avoidance responsibility and higher IDs take 90%.
Actors that have reached their goals take 90% when interacting with unfinished
actors, regardless of ID. Other stationary obstacles leave avoidance to the mover.

Small positional corrections also separate actors inside an 8 cm personal-space
margin, using the same 10/90 ID split. Total correction is capped at 4 cm per actor
per tick over at most three sweeps. If one actor has no room against a wall or
permission boundary, the other can take the correction. Two arrived actors do not
push each other just to restore the personal-space margin.
Both steering and positional corrections check physical floor connections,
permissions and radius clearance against indexed ECM contours. A final simultaneous
swept-disc check prevents crossing or overlapping between ticks; if necessary it
stops proposals. ID priority never overrides collision clearance. Positional pushes
and emergency stops take precedence over locomotion acceleration limits.

Actors that stop making route progress report **Waiting** and request another route
after sustained blockage, with staggered cooldowns. **No route** actors retry on a
cooldown or can receive a new destination. Removing a blocker allows waiting actors
to resume. Replanning uses static navigation; it does not turn other actors into
ECM obstacles or guarantee resolution of every dense or single-width deadlock.
An arrived actor facing approaching traffic tries a short sidestep, choosing a
reachable spot clear of the passer's route and goal. It waits briefly after traffic
clears before returning to its unchanged destination. Positional pushes can also
move it aside, with the same floor, permission and body-clearance checks. This is
local yielding; a crowded or narrow area may offer no safe place to step aside.
Frame catch-up is capped at 0.25 seconds. Render positions interpolate fixed ticks;
pausing and resuming synchronize interpolation to prevent backward jumps.

`ecm::GroundQuery` retains the prepared physical floor topology and the map's
forbidden surfaces. Initial placement selects the nearest physical height before
checking permission. Movement traces every crossed grid column through physical
neighbor connections, including across chart seams; it never reselects a floor
by proximity each frame. Target elevation is ignored during movement. A capsule's
feet therefore follow the retained stair tread heights even when its ECM route
contains a straight incline. Invalid or ambiguous connections reject movement
rather than falling back to another floor. Grounding uses the
prepared grid resolution (which can grow with the cell budget), not exact mesh
contact, and step changes in height are immediate.
The four cardinal transitions from each surface are resolved once when constructing
the query, preserving nearest-height selection and ambiguity rejection. Physical
interaction traces reuse these transitions; restricted movement uses a separate
permission-filtered table when necessary. Each table costs 16 bytes per physical
surface, shared by actors using the same navigation profile.

This is kinematic crowd movement: there are no triangle/capsule physics sweeps,
gravity or foot animation. `GroundQuery::move` optionally
checks a horizontal radius against cached chart boundary indices; the default zero
radius retains the earlier center-only behavior. `sameFloor` tests local physical
connectivity while ignoring permissions, so actors with different permission maps
can still avoid each other. Rendered capsules live under the viewer's excluded root.
Membership/size changes replace one actor layer; moving transforms and arrival
colors are batched into one stage ordinal and hierarchy update per frame. The debug
ECM overlay is not rebuilt for actor animation.

### Obstacle meshes

The portable libraries accept simplified obstacle meshes through `ecm/Obstacles.h`.
Each `ecm::Obstacle` has a unique ID, a local triangle mesh in stage units and a
column-major affine transform. Closed meshes block their solid interiors; open
meshes block the cells touched by their faces. Supply simple collision geometry;
this API does not simplify or reconstruct render meshes automatically.

```cpp
ecm::Obstacle crate;
crate.id = 1;
crate.mesh = simplifiedCrateMesh;
crate.transform[12] = worldX; // translation in stage units

// Standalone navigation: previousMap remains immutable and usable by readers.
auto nextMap = ecm::updateObstacles(previousMap, {crate});

// A crowd with existing actors: replace the complete obstacle set between ticks.
crowd.setObstacles({crate});
crate.transform[12] += oneMeterInStageUnits;
crowd.setObstacles({crate});
crowd.setObstacles({}); // remove all obstacles
```

Updates rasterize obstacle volumes against the prepared physical surfaces and actor
height. They preserve floor identities, area permissions and underlying geometry;
obstacle tops never become walkable floors. Occupancy is conservative at the
prepared grid resolution. Radius clearance is checked against the resulting
contours, and all overlapping charts covering a changed surface are rebuilt.
Unchanged charts retain their geometry. `BuildStats::rebuiltCharts`, `reusedCharts`
and `obstacleCells` describe the update. Rebuilding operates on whole charts, not
individual Voronoi cells; a single-layer scene therefore rebuilds its single chart.

`Crowd::setObstacles` constructs every active permission profile before switching
any actors. Remaining routes are checked against the new collision geometry;
valid routes continue without another A* query, while invalid or previously blocked
routes enter the existing two-per-tick queue. Removing a blockage wakes blocked
actors immediately. New actors supplied with the original map use the current
obstacles too. An update covering a live actor, including its radius clearance,
throws and leaves the crowd unchanged. Reset likewise rejects a covered checkpoint.

Updates are explicit and synchronous. The standalone immutable-map operation can
run on a caller-owned worker; the crowd API blocks until construction completes.
There is no continuous collision prediction for moving mesh obstacles or automatic
stationary/moving classification. The viewer does not automatically import dynamic
obstacles from USD or reconstruct simplified meshes from render geometry.

In the viewer, expand **Actor simulation**, set **Obstacle count**, then click
**Add obstacles** below **Spawn actors**. Each click adds another batch of orange
boxes, with each world-axis length sampled independently from 0.5 to 1.5 meters.
Boxes sit on flat walkable floor. Placement checks the entire footprint, existing
obstacle bounds, actor bodies, their currently rendered positions, reset positions
and destinations. It keeps clearance for conservative obstacle rasterization and
reports a partial count when the requested batch cannot fit. The viewer updates
actor navigation, the ECM overlay and the preview route after placement. Boxes can
also be added before spawning actors; later spawns respect them. Clearing/recreating
the ECM or successfully loading another scene removes the generated boxes.

Enable **Move obstacles** to continuously relocate existing boxes while actors run.
**Obstacles per update** defaults to one, and **Update interval (s)** defaults to
one second. The scheduler visits boxes in rotation; a box without a safe nearby
position is skipped. Each accepted relocation jumps at most 1 m horizontally,
preserving its ID, size and floor height. Actor bodies, rendered positions,
reset points and destinations remain protected. These are discrete relocations,
not swept physical movement. No updates are queued while actors are paused, and
the next interval starts after the preceding update finishes, avoiding catch-up
bursts if reconstruction takes longer than the configured interval.

The panel reports average/maximum frame time over the last 120 frames, simulation
and route-planning time, and the last/maximum obstacle-update cost. The detailed
costs separate placement, preview-map reconstruction, crowd-profile updates,
box transforms, ECM overlays and preview path queries. Crowd-profile time includes
its map reconstruction and route validation; queued actor path searches are counted
in normal simulation planning time. Automatic updates run in the normal frame loop
without a busy dialog or discarded simulation delta, so stalls remain visible.
Changed box translations update their existing render meshes; membership or geometry
changes replace the obstacle layer. Navigation still rebuilds whole affected charts,
so moving one box can remain expensive in a large single-chart scene.

For a repeatable stress run (actor and initial box placement seeds are 42 while
profiling), the same controls are available on the command line:

```bat
run.bat scenes\twoFloorWarehouse.usda --actors 100 --obstacles 30 --move-obstacles --obstacles-per-update 1 --obstacle-interval 1 --profile-frames 300
```

Each completed update also prints its phase timings. Turning off **Move obstacles**
retains the last update measurements while frame timings continue, allowing a
comparison with the stationary-box case.

### Profiling

```bat
build.bat -DCROWDSIM_BUILD_PROFILER=ON
build\Release\ecm_profile.exe scenes\warehouseNoRoof.usd 5
build\Release\ecm_profile.exe scenes\stairs.usdc 5 --area-variants
build\Release\ecm_profile.exe scenes\stairs.usdc 1 --multifloor-check
build\Release\ecm_profile.exe scenes\stairs.usdc 1 --path-profile 5.057426 -3.114924 .039915 5.057426 -3.114924 3.614216 --path-batch 100
build\Release\ecm_profile.exe scenes\twoFloorWarehouse.usda 1 --multifloor-check
build\Release\ecm_profile.exe scenes\twoFloorWarehouse.usda 1 --path-profile 10 16.3 0 10 17.6 4 --path-batch 100
build\Release\crowd_profile.exe scenes\twoFloorWarehouse.usda 42 180
build\Release\crowd_profile.exe scenes\warehouseNoRoof.usd 42 30 --actors 200
build\Release\crowdSim_viewer.exe scenes\warehouseNoRoof.usd --crowd --profile-frames 300
build\Release\crowdSim_viewer.exe scenes\warehouseNoRoof.usd --actors 200 --profile-frames 300
```

The viewer's `--profile-frames N` prints average simulation, actor-stage update,
RTX and presentation times, then exits after N measured frames following 30 warmup
frames. With actors it uses seed 42 for repeatable starts and goals, and also prints
simulation phases: route planning, neighbor lookup, steering and grounding,
positional separation, swept collision safety, and state updates. Timings include
all fixed simulation ticks executed within each rendered frame. Detailed simulation
clocks are disabled outside profiling mode. Total frame time uses elapsed wall time
across the measurement window, including event processing and title updates between
presented frames. Scene loading, navigation preparation,
spawning and initial actor-stage setup are reported separately. Run without `--crowd` to
measure rendering alone, or add `--ecm` to include the navigation overlay.

In the no-roof warehouse with 100 actors (Release, seed 42, 1600×1000 window),
indexing point-containment rays raised the last ten frames of a 60-frame run from
1.35 to 36.5 FPS on the development machine in the original render-loop timing
(which excluded some window/event overhead). Simulation time fell from about
719 to 8 ms per frame. These figures exclude the initial actor-stage setup by
comparing the final ten-frame windows. Containment uses the existing boundary BVH
and the same crossing rule, including holes and nested regions; it no longer scans
every boundary segment for each candidate velocity. Rendering settings and crowd
behavior were unchanged. Frame rates depend on hardware and camera position.

`crowd_profile scene.usd [seed=42] [seconds=180] [--actors N]` runs 100 randomly placed actors
without RTX. It prints arrivals, actors stalled over a 30-second position window,
unfinished actors near the warehouse stairs, route-query counts, simulation CPU
time and minimum swept body gap. It checks every actor's full movement against
static clearance and floor connectivity, and checks simultaneous swept actor pairs
for overlap on every tick. A scenario hash identifies the initial positions, goals
and actor settings, allowing comparisons to verify identical assignments. Timing
includes these validation checks and excludes scene setup; it is not viewer frame
time. The profiler uses the production algorithm without experimental mode switches.
Add `--details` after the duration to print unfinished actors' positions, goals,
nearest actor distances and direct-goal visibility to stderr.

#### No-roof warehouse frame profile before the later scaling fixes (2026-12-03)

Release, `scenes/warehouseNoRoof.usd`, 100 actors, seed 42, default camera and ECM
overlay. Window 1600×1000, RTX image 1360×1000, VSync enabled. Hardware: Intel
Core i7-13700KF and NVIDIA RTX PRO 6000 Blackwell Workstation Edition. The run
measured 300 frames after 30 warmup frames: 9.58 seconds, 575 fixed simulation
ticks and two route queries. All 100 actors remained present; six were at their
goals at the end of the window. Normal moving and yielding actors were included.

All costs below are wall-clock milliseconds per rendered frame, including every
simulation tick performed for that frame. Small differences are rounding.

| Step | ms/frame | Share |
| --- | ---: | ---: |
| Route planning and tick preparation | 0.025 | 0.1% |
| Neighbor grid, pair generation and floor connectivity | 1.652 | 5.2% |
| Avoidance, yielding, route following and grounding/clearance | 7.934 | 24.8% |
| Positional separation | 0.007 | <0.1% |
| Simultaneous swept collision safety | 0.002 | <0.1% |
| Actor state and route-progress updates | 0.009 | <0.1% |
| Actor interpolation and stage transform/color updates | 7.39 | 23.1% |
| RTX rendering, stage synchronization and image readback | 11.37 | 35.6% |
| Image upload, ImGui draw and buffer swap | 0.72 | 2.3% |
| UI, window events/title updates and remaining overhead | 2.82 | 8.8% |
| **Complete frame** | **31.93** | **100%** |

That is **31.32 FPS** across the full measurement window. Simulation accounts for
9.64 ms/frame in total; its detailed clocks are subsets of that total. RTX,
avoidance/grounding and actor-stage updates together account for about 84% of the
frame. The RTX row includes API waits and CPU image readback; it is not a pure GPU
kernel measurement. No per-query timers were added inside the avoidance loop.

Separately measured startup costs from the same run:

| Startup step | Time |
| --- | ---: |
| Runtime initialization, USD loading, viewer setup and first RTX image | 8.141 s |
| Extracting 30,964,788 scene triangles | 2.527 s |
| Physical navigation preparation (voxelization, floors, etc.) | 6.010 s |
| ECM variant mask/outline/Voronoi/graph phases, summed | 0.531 s |
| Sampling and spawning 100 actors, including shared navigation setup | 0.015 s |
| Initial actor-stage geometry, queries and transforms | 3.225 s |
| Route planning during warmup: 107 queries including retries | 0.453 s |

These startup rows are selected measured costs, not an end-to-end startup total.
Most initial paths are computed during warmup, which explains their small cost
in the steady-frame table. Reproduce with the `--profile-frames 300` command above;
timings vary with hardware, camera, active traffic and system load. Raw output from
this measurement is in `out/warehouse-profile-wall.log` (an ignored local artifact).

#### Scaling the no-roof warehouse to 200 actors before fixes (2026-12-03)

Same machine, scene, camera, seed and 300-frame measurement procedure as above.
Both runs retain all spawned actors. The 100-actor window covers 9.58 seconds
(six arrived at its end); the slower 200-actor window covers 41.33 seconds
(83 arrived at its end), so these are observed traffic windows rather than
identical snapshots of traffic.

| Measurement | 100 actors | 200 actors |
| --- | ---: | ---: |
| Complete frame | 31.93 ms | 137.77 ms |
| Frame rate | 31.32 FPS | 7.26 FPS |
| Simulation ticks per rendered frame | 1.92 | 8.29 |
| Simulation cost per tick | 5.03 ms | 12.54 ms |
| Neighbor lookup/connectivity per tick | 0.862 ms | 3.101 ms |
| All simulation work per rendered frame | 9.64 ms | 103.89 ms |
| Actor-stage updates per rendered frame | 7.39 ms | 18.18 ms |
| RTX and image readback per rendered frame | 11.37 ms | 12.06 ms |
| Path queries during the measured window | 2 | 4972 |

Doubling actor density increases neighbor work per tick by about 3.6 times here.
The other amplifier is fixed-step catch-up: `Crowd::advance` tries to maintain
60 simulation ticks per second, so slower frames require more ticks before the
next render. A roughly 2.5-times more expensive tick combines with 4.3-times more
ticks per frame to produce about 10.8-times more simulation work per frame. The
200-actor run spends roughly 75% of wall time in simulation, leaving less time for
rendering. The 0.25-second catch-up clamp is not reached by the average frame.

The 200-actor run also continuously filled the two-paths-per-tick planning budget.
Failed random-goal routes could immediately resample and requeue a goal in `plan`,
so that retry path bypassed the normal blocked-actor cooldown. A separate
60-frame audit counted 1,412 failed path queries out of 1,424 attempts (99.2%).
This confirms avoidable failed-route retry churn, not just additional ordinary
route planning. Path failures are counted separately by the optional profiler.
No avoidance, collision or simulation scheduling behavior was changed for that
measurement.

#### After the retry, connectivity and clearance-query fixes (2026-12-03)

The same 200-actor, seed-42, 300-frame profiling command now measures:

| Measurement | Before | After |
| --- | ---: | ---: |
| Complete frame | 137.77 ms | 44.17 ms |
| Frame rate | 7.26 FPS | 22.64 FPS |
| Simulation per rendered frame | 103.89 ms | 7.45 ms |
| Simulation cost per tick | 12.54 ms | 2.81 ms |
| Neighbor lookup/connectivity per tick | 3.101 ms | 1.014 ms |
| Steering/grounding per tick | 7.560 ms | 1.666 ms |
| Path queries per second of wall time | 120.3 | 2.7 |

The fixes preserve the 60 Hz simulation and full swept collision safety:

- Failed random-goal routes respect their staggered retry cooldown even after
  selecting a replacement goal.
- Floor queries cache cardinal transitions once, preserving physical connectivity,
  closest-height selection, permission variants and ambiguity rejection.
- Avoidance scores candidates before grounding them. A candidate that cannot beat
  the best valid choice needs no clearance query; the velocity selection is identical.

The new measurement window contains 795 ticks over 13.25 seconds, with 36 path
queries (23 failed and cooled down) and 12 arrived actors. Actor-stage updates now
cost 21.37 ms/frame, RTX plus readback 11.72 ms, presentation 0.71 ms, and remaining
UI/window/loop overhead about 2.92 ms. The old slower window included more late
traffic, with 83 actors arrived; the rows are measurements of the same benchmark
procedure, not identical traffic snapshots. Raw new output is in
`out/warehouse-200-final-fixed.log`.

Both Debug and Release pass all nine test suites, including disconnected-goal
cooldown, clearance-query budget, forbidden-area and stacked-floor regressions.
The independent profiler also passed every full-movement and swept-pair safety
check for 200 no-roof warehouse actors over 30 simulated seconds (minimum swept
body gap 6.36 cm), and for the three 100-actor two-floor warehouse seeds over up
to 180 seconds. Their final arrivals were 100, 100 and 93, with no unfinished
actors on the stairs.

#### After batching actor stage writes (2026-12-03)

`RtxView::setActors` now addresses all actor prims through one ordered path-list
query. A frame writes every transform in a single `omni:xform` operation (and colors
in one operation, only when an actor's arrival state changes) instead of one write
per actor. The same 200-actor, seed-42, 300-frame run on `warehouseNoRoof.usd`
measures:

| Measurement | Per-actor writes | Batched |
| --- | ---: | ---: |
| Complete frame | 44.17 ms | 16.05 ms |
| Frame rate | 22.64 FPS | 62.3 FPS |
| Actor-stage updates per frame | 21.37 ms | 0.71 ms |
| Initial actor-stage setup | ~3.2 s (100 actors) | 0.27 s (200 actors) |

The frame is now bounded by RTX rendering and readback (11.55 ms) and VSync. Traffic
windows differ between runs, as noted above.

#### Reachable random goals (2026-12-03)

`ecm::GroundQuery` now labels connected regions of permitted physical links, and
`randomPoint(..., &origin)` samples only the origin's region (`connected()` tests two
locations). `Crowd` uses it for every random goal, including replacements after a
failed route, so random actors can no longer be sent to a goal on an unreachable
island. `addRandom` skips starts that have no open reachable goal. Narrow passages
that only radius clearance closes can still fail a query; those retry on the normal
cooldown. In the 200-actor, 300-frame warehouse run, steady-state path queries fell
from 10 (6 failed) to 1 (1 failed) and planning from 0.08 to 0.009 ms/frame. Spawning
200 actors grew from 88 to 221 ms because the regions are computed at construction.
`crowd_profile` (200 actors, 30 s) still reports a minimum swept body gap of 7.8 cm
and no goal conflicts.

#### Warehouse traffic comparison (2026-12-03)

Release, 100 actors, radius 0.3 m, height 1.8 m, speed 1.4 m/s, acceleration 2 m/s²,
5 cm cells, 180 simulated seconds. The original velocity-only controller and the
current controller used identical starts and separated goals in each seed, verified
by matching scenario hashes. Both used the same open-goal policy. Every tick checked
wall clearance, connected-floor movement and swept body separation.

| Seed | Original arrivals | Current arrivals | Original unfinished at stairs | Current unfinished at stairs |
| --- | ---: | ---: | ---: | ---: |
| 42 | 55 | 100 | 11 | 0 |
| 123 | 43 | 100 | 25 | 0 |
| 2026 | 34 | 93 | 22 | 0 |

All six runs passed the safety checks. A few non-stair stalls remain; these runs
demonstrate improved traffic, not universal deadlock freedom. The production code
keeps one approach: actor-relative right-hand preference, bounded weighted positional
separation, yielding by arrived actors, and a fully validated direct-goal connector after local detours. Fixed
lane-offset experiments and runtime experiment switches were removed.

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
