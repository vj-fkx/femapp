#pragma once

// Feature 025 (design §5.4; REQ-025-22 to 24): helpers shared by the solid
// surface, the cut section and the face picker. Private to the render module.

#include <fem/core/mesh.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/plane_scene.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

namespace fem::render::detail {

inline std::array<float, 3> toFloats(const Eigen::Vector3d& v)
{
    return {static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z())};
}

inline Eigen::Vector3d toVector(const std::array<float, 3>& v)
{
    return {static_cast<double>(v[0]), static_cast<double>(v[1]), static_cast<double>(v[2])};
}

// The centre of the box of `nodes`; zero without any.
inline Eigen::Vector3d boxCentre(const core::Mesh& mesh, std::span<const core::NodeIndex> nodes)
{
    if (nodes.empty()) {
        return Eigen::Vector3d::Zero();
    }
    Eigen::Vector3d low = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    Eigen::Vector3d high = -low;
    for (const core::NodeIndex node : nodes) {
        const Eigen::Vector3d p = mesh.nodeCoordinates(node);
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
    }
    return 0.5 * (low + high);
}

// Möller–Trumbore, both sides: the parameter s along the ray and the
// barycentric (u, v) of b and c; nullopt when the ray misses.
struct RayHit
{
    double s = 0.0;
    double u = 0.0;
    double v = 0.0;
};

inline std::optional<RayHit> rayTriangle(const Eigen::Vector3d& origin,
                                         const Eigen::Vector3d& direction, const Eigen::Vector3d& a,
                                         const Eigen::Vector3d& b, const Eigen::Vector3d& c)
{
    const Eigen::Vector3d ab = b - a;
    const Eigen::Vector3d ac = c - a;
    const Eigen::Vector3d p = direction.cross(ac);
    const double det = ab.dot(p);
    const double scale = ab.norm() * ac.norm();
    if (!(std::abs(det) > 1e-14 * scale) || !std::isfinite(det)) {
        return std::nullopt; // degenerate or seen edge on
    }
    const double inverse = 1.0 / det;
    const Eigen::Vector3d t = origin - a;
    const double u = t.dot(p) * inverse;
    constexpr double kTolerance = 1e-9;
    if (u < -kTolerance || u > 1.0 + kTolerance) {
        return std::nullopt;
    }
    const Eigen::Vector3d q = t.cross(ab);
    const double v = direction.dot(q) * inverse;
    if (v < -kTolerance || u + v > 1.0 + kTolerance) {
        return std::nullopt;
    }
    return RayHit{.s = ac.dot(q) * inverse, .u = u, .v = v};
}

// Whether a hit at parameter s along the ray of `camera` is in view: in
// front of a perspective camera; anywhere for an orthographic one (its ray
// starts at the camera, which the box of the model may enclose).
inline bool inView(const Camera& camera, double s)
{
    return camera.projection() == Projection::Orthographic || s > 0.0;
}

// The triangle of `scene` drawn with `scale` nearest to the viewer under
// `pixel`, among those `accept(triangle, hit)` lets through.
struct SceneHit
{
    std::size_t triangle = 0;
    RayHit hit;
    Eigen::Vector3d drawn = Eigen::Vector3d::Zero(); // the point, scene frame
};

template <typename Accept>
std::optional<SceneHit> nearestTriangle(const PlaneScene& scene, double scale, const Camera& camera,
                                        const Vec2& pixel, const Accept& accept)
{
    const Ray ray = camera.rayThrough(pixel);
    const Eigen::Vector3d origin = ray.origin - scene.origin();
    const auto vertices = scene.vertices();
    const auto triangles = scene.triangles();
    const auto drawnAt = [&](std::uint32_t k) {
        const PlaneVertex& v = vertices[k];
        return Eigen::Vector3d(toVector(v.position) + scale * toVector(v.displacement));
    };
    std::optional<SceneHit> best;
    for (std::size_t t = 0; t * 3 + 2 < triangles.size(); ++t) {
        const Eigen::Vector3d a = drawnAt(triangles[3 * t]);
        const Eigen::Vector3d b = drawnAt(triangles[3 * t + 1]);
        const Eigen::Vector3d c = drawnAt(triangles[3 * t + 2]);
        const auto hit = rayTriangle(origin, ray.direction, a, b, c);
        if (!hit || !inView(camera, hit->s) || (best && hit->s >= best->hit.s) ||
            !accept(t, *hit)) {
            continue;
        }
        best = SceneHit{.triangle = t,
                        .hit = *hit,
                        .drawn = (1.0 - hit->u - hit->v) * a + hit->u * b + hit->v * c};
    }
    return best;
}

} // namespace fem::render::detail
