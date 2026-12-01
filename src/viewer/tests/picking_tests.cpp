#include "Camera.h"
#include <cmath>
#include <cstdio>
#include <ecm/Ecm.h>
#include <stdexcept>

namespace
{
void expect(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}
bool close(ecm::Vec3 a, ecm::Vec3 b)
{
    return std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z) < 1e-5;
}
void quad(ecm::TriangleMesh &mesh, double x0, double y0, double x1, double y1, double slope = 0)
{
    const auto first = uint32_t(mesh.vertices.size());
    mesh.vertices.insert(mesh.vertices.end(),
                         {{x0, y0, slope * x0}, {x1, y0, slope * x1}, {x1, y1, slope * x1}, {x0, y1, slope * x0}});
    mesh.indices.insert(mesh.indices.end(), {first, first + 1, first + 2, first, first + 2, first + 3});
}
ecm::BuildSettings settings()
{
    ecm::BuildSettings s;
    s.up = ecm::UpAxis::Z;
    return s;
}
void cameraRays()
{
    viewer::Camera camera;
    camera.look_at({0, 0, 10}, {0, 0, 0});
    camera.fov = 90;
    auto ray = camera.ray(0, 0, 2);
    expect((ray.origin - camera.pos).magnitude() < 1e-6f && (ray.direction - camera.forward).magnitude() < 1e-6f,
           "Perspective center ray follows the rendered camera.");
    ray = camera.ray(1, 1, 2);
    viewer::Vec3 expected{2, 1, -1};
    expected.normalize();
    expect((ray.direction - expected).magnitude() < 1e-6f, "Perspective ray uses vertical FOV and viewport aspect.");
    camera.horizontalOffset = 0.25f;
    camera.verticalOffset = -0.25f;
    ray = camera.ray(0, 0, 2);
    expected = {0.5f, -0.5f, -1};
    expected.normalize();
    expect((ray.direction - expected).magnitude() < 1e-6f, "Perspective ray respects aperture offsets.");
    camera.orthographic = true;
    camera.orthographicHeight = 8;
    ray = camera.ray(0, 0, 2);
    expect((ray.origin - viewer::Vec3{2, -2, 10}).magnitude() < 1e-6f, "Orthographic center includes lens offsets.");
    ray = camera.ray(0.5f, -0.5f, 2);
    expect((ray.origin - viewer::Vec3{6, -4, 10}).magnitude() < 1e-6f &&
               (ray.direction - camera.forward).magnitude() < 1e-6f,
           "Orthographic rays shift origin, not direction.");
    camera.orthographic = false;
    camera.horizontalOffset = camera.verticalOffset = 0;
    camera.orbitUp = {0, 0, 1};
    camera.look_at({3, -8, 10}, {2, 1, 0});
    ray = camera.ray(0, 0, 1.7f);
    expect((ray.direction - camera.forward).magnitude() < 1e-6f, "Rotated Z-up center ray is correct.");
}
void terrainRays()
{
    ecm::TriangleMesh mesh;
    quad(mesh, 0, 0, 10, 10);
    auto marker = mesh;
    for (auto &p : marker.vertices)
        p.z = 5;
    const auto scene = ecm::prepare(mesh, settings(), {{1, marker}});
    ecm::Vec3 hit;
    expect(ecm::raycastFloor(scene, {2, 3, 10}, {0, 0, -2}, hit) && close(hit, {2, 3, 0}),
           "Vertical ray hits terrain, ignoring elevated marker geometry.");
    expect(ecm::raycastFloor(scene, {-3, 5, 8}, {1, 0, -1}, hit) && close(hit, {5, 5, 0}),
           "Oblique ray enters the terrain grid from outside.");
    expect(ecm::raycastFloor(scene, {13, 5, 8}, {-1, 0, -1}, hit) && close(hit, {5, 5, 0}),
           "Negative-direction grid traversal works.");
    expect(ecm::raycastFloor(scene, {2, 3, -10}, {0, 0, 1}, hit) && close(hit, {2, 3, 0}),
           "A forward hit from below works.");
    expect(!ecm::raycastFloor(scene, {2, 3, 10}, {0, 0, 1}, hit), "Terrain behind the ray is rejected.");
    expect(!ecm::raycastFloor(scene, {2, 3, 10}, {1, 0, 0}, hit), "Parallel rays have no unique terrain hit.");
    expect(!ecm::raycastFloor(scene, {2, 3, 10}, {0, 0, 0}, hit), "Zero rays are rejected.");
    expect(!ecm::raycastFloor(scene, {2, 3, 10}, {NAN, 0, -1}, hit), "Nonfinite rays are rejected.");
    expect(!ecm::raycastFloor(scene, {-5, 3, 10}, {0, 0, -1}, hit), "A ray missing the terrain bounds is rejected.");
    expect(!ecm::raycastFloor(ecm::PreparedScene{}, {2, 3, 10}, {0, 0, -1}, hit), "Unprepared terrain returns no hit.");
    const auto blocked = ecm::build(scene, {-1});
    expect(blocked.empty() && ecm::raycastFloor(scene, {2, 3, 10}, {0, 0, -1}, hit),
           "Forbidden terrain remains pickable for debugging invalid endpoints.");
    // End-to-end camera ray -> floor hit -> path, with two different image locations.
    viewer::Camera camera;
    camera.orbitUp = {0, 1, 0};
    camera.look_at({5, 5, 10}, {5, 5, 0});
    camera.fov = 40;
    const auto a = camera.ray(-0.4f, 0.2f, 1), b = camera.ray(0.4f, -0.2f, 1);
    ecm::Vec3 start, goal;
    expect(ecm::raycastFloor(scene, {a.origin.x, a.origin.y, a.origin.z}, {a.direction.x, a.direction.y, a.direction.z},
                             start) &&
               ecm::raycastFloor(scene, {b.origin.x, b.origin.y, b.origin.z},
                                 {b.direction.x, b.direction.y, b.direction.z}, goal),
           "Both screen rays hit the floor.");
    ecm::Path path;
    expect(ecm::findPath(ecm::build(scene, {1}), start, goal, path), "Picked endpoints produce a path.");
}
void holesSlopesAndUnits()
{
    ecm::TriangleMesh mesh;
    quad(mesh, 0, 0, 4, 10);
    quad(mesh, 6, 0, 10, 10);
    quad(mesh, 4, 8, 6, 10);
    auto scene = ecm::prepare(mesh, settings());
    ecm::Vec3 hit;
    expect(!ecm::raycastFloor(scene, {5, 5, 10}, {0, 0, -1}, hit), "Terrain holes are not picked as a flat plane.");
    expect(ecm::raycastFloor(scene, {-1, 5, 5}, {1, 0, -0.5}, hit) && close(hit, {9, 5, 0}),
           "Grid traversal reaches later walkable cells after a hole.");
    mesh = {};
    quad(mesh, 0, 0, 10, 10, 0.1);
    scene = ecm::prepare(mesh, settings());
    expect(ecm::raycastFloor(scene, {4, 3, 10}, {0, 0, -1}, hit) && hit.z >= 0.4 && hit.z <= 0.411,
           "Terrain picks use the retained slope heights.");
    mesh = {};
    quad(mesh, 0, 0, 1000, 1000);
    for (auto &p : mesh.vertices)
        p = {p.x, 0, p.y};
    auto config = settings();
    config.up = ecm::UpAxis::Y;
    config.metersPerUnit = 0.01;
    scene = ecm::prepare(mesh, config);
    expect(ecm::raycastFloor(scene, {200, 1000, 300}, {0, -1, 0}, hit) && close(hit, {200, 0, 300}),
           "Y-up centimeter terrain picks return world/stage coordinates.");
}
} // namespace
int main()
{
    try
    {
        cameraRays();
        terrainRays();
        holesSlopesAndUnits();
        std::puts("Viewer picking tests passed.");
        return 0;
    }
    catch (const std::exception &e)
    {
        std::printf("FAILED: %s\n", e.what());
        return 1;
    }
}
