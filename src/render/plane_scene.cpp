#include "pick_util.hpp"

#include <fem/render/plane_scene.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace fem::render {

namespace {

std::array<float, 3> toFloats(const Eigen::Vector3d& v)
{
    return {static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z())};
}

Eigen::Vector3d toVector(const std::array<float, 3>& v)
{
    return {static_cast<double>(v[0]), static_cast<double>(v[1]), static_cast<double>(v[2])};
}

// The Quad4 bilinear map, corners at (-1, -1), (1, -1), (1, 1), (-1, 1).
Eigen::Vector2d quadPoint(const std::array<Eigen::Vector2d, 4>& p, const Eigen::Vector2d& xi)
{
    const double a = 1.0 - xi.x();
    const double b = 1.0 + xi.x();
    const double c = 1.0 - xi.y();
    const double d = 1.0 + xi.y();
    return 0.25 * (a * c * p[0] + b * c * p[1] + b * d * p[2] + a * d * p[3]);
}

// REQ-024-19: the local coordinates of `q` in the quadrilateral `p` (2D), by
// Newton from the centre; clamped to [-1, 1].
Eigen::Vector2d quadLocal(const std::array<Eigen::Vector2d, 4>& p, const Eigen::Vector2d& q)
{
    Eigen::Vector2d xi = Eigen::Vector2d::Zero();
    constexpr int kIterations = 30;
    for (int it = 0; it < kIterations; ++it) {
        const Eigen::Vector2d r = quadPoint(p, xi) - q;
        Eigen::Matrix2d j;
        j.col(0) = 0.25 * ((1.0 - xi.y()) * (p[1] - p[0]) + (1.0 + xi.y()) * (p[2] - p[3]));
        j.col(1) = 0.25 * ((1.0 - xi.x()) * (p[3] - p[0]) + (1.0 + xi.x()) * (p[2] - p[1]));
        const double det = j.determinant();
        if (det == 0.0 || !std::isfinite(det)) {
            break;
        }
        const Eigen::Vector2d step = j.inverse() * r;
        xi -= step;
        xi = xi.cwiseMax(-2.0).cwiseMin(2.0);
        if (step.norm() < 1e-12) {
            break;
        }
    }
    return xi.cwiseMax(-1.0).cwiseMin(1.0);
}

} // namespace

std::shared_ptr<const PlaneScene> PlaneScene::fromParts(const Eigen::Vector3d& origin,
                                                        std::vector<PlaneVertex> vertices,
                                                        std::vector<std::uint32_t> triangles,
                                                        std::vector<std::uint32_t> edges,
                                                        std::vector<std::uint32_t> triangleElements)
{
    auto scene = std::make_shared<PlaneScene>();
    scene->m_origin = origin;
    scene->m_vertices = std::move(vertices);
    scene->m_triangles = std::move(triangles);
    scene->m_edges = std::move(edges);
    scene->m_triangleElements = std::move(triangleElements);
    return scene;
}

std::shared_ptr<const PlaneScene> buildPlaneScene(const core::StaticResult& result)
{
    auto scene = std::make_shared<PlaneScene>();
    scene->m_corners = core::planeCorners(result);
    const core::PlaneCorners& corners = scene->m_corners;
    if (!result.mesh || corners.count() == 0) {
        return scene;
    }
    const core::Mesh& mesh = *result.mesh;

    // The origin: the centre of the box of the corners' nodes.
    Eigen::Vector3d low = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    Eigen::Vector3d high = -low;
    for (const core::NodeIndex node : corners.nodes) {
        const Eigen::Vector3d p = mesh.nodeCoordinates(node);
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
    }
    scene->m_origin = 0.5 * (low + high);

    scene->m_vertices.reserve(corners.nodes.size());
    for (const core::NodeIndex node : corners.nodes) {
        const auto n = static_cast<std::size_t>(node);
        const Eigen::Vector3d u =
            n < result.displacements.size() ? result.displacements[n] : Eigen::Vector3d::Zero();
        scene->m_vertices.push_back(
            {.position = toFloats(mesh.nodeCoordinates(node) - scene->m_origin),
             .displacement = toFloats(u)});
    }

    // REQ-024-20: two triangles per Quad4 (diagonal 0-2), one per Tri3, and
    // the sides of every element.
    for (std::size_t e = 0; e < corners.elements.size(); ++e) {
        const std::uint32_t first = corners.offsets[e];
        const std::uint32_t count = corners.offsets[e + 1] - first;
        const auto element = static_cast<std::uint32_t>(e);
        for (std::uint32_t k = 1; k + 1 < count; ++k) {
            scene->m_triangles.insert(scene->m_triangles.end(), {first, first + k, first + k + 1});
            scene->m_triangleElements.push_back(element);
        }
        for (std::uint32_t k = 0; k < count; ++k) {
            scene->m_edges.insert(scene->m_edges.end(), {first + k, first + (k + 1) % count});
        }
    }
    return scene;
}

std::shared_ptr<const std::vector<float>> planeValues(const core::PlaneField& field)
{
    return std::make_shared<const std::vector<float>>(field.values);
}

std::optional<PlanePick> pickPlane(const PlaneScene& scene, double scale, const Camera& camera,
                                   const Vec2& pixel)
{
    if (scene.empty()) {
        return std::nullopt;
    }
    const detail::Projector projector(camera, scene.origin());
    const auto vertices = scene.vertices();
    const auto drawnAt = [&](std::uint32_t corner) {
        const PlaneVertex& v = vertices[corner];
        return Eigen::Vector3d(toVector(v.position) + scale * toVector(v.displacement));
    };
    std::vector<detail::ScreenPoint> screen;
    screen.reserve(vertices.size());
    for (std::uint32_t c = 0; c < vertices.size(); ++c) {
        screen.push_back(projector.project(drawnAt(c)));
    }

    // The front-most triangle under the pixel.
    const auto triangles = scene.triangles();
    std::optional<std::size_t> hit;
    Eigen::Vector3d hitPoint = Eigen::Vector3d::Zero();
    double hitDepth = std::numeric_limits<double>::infinity();
    const Ray ray = camera.rayThrough(pixel);
    for (std::size_t t = 0; t * 3 + 2 < triangles.size(); ++t) {
        const std::uint32_t a = triangles[3 * t];
        const std::uint32_t b = triangles[3 * t + 1];
        const std::uint32_t c = triangles[3 * t + 2];
        if (!screen[a].inFront || !screen[b].inFront || !screen[c].inFront ||
            !detail::pointInTriangle(pixel, screen[a].pixel, screen[b].pixel, screen[c].pixel)) {
            continue;
        }
        // The point of the triangle on the ray of the pixel (in the scene's
        // frame), else the screen barycentre (seen edge on).
        const Eigen::Vector3d pa = drawnAt(a);
        const Eigen::Vector3d pb = drawnAt(b);
        const Eigen::Vector3d pc = drawnAt(c);
        const Eigen::Vector3d normal = (pb - pa).cross(pc - pa);
        const Eigen::Vector3d origin = ray.origin - scene.origin();
        const double across = ray.direction.dot(normal);
        Eigen::Vector3d point = (pa + pb + pc) / 3.0;
        double depth = (screen[a].depth + screen[b].depth + screen[c].depth) / 3.0;
        if (across != 0.0 && std::isfinite(across)) {
            const double s = (pa - origin).dot(normal) / across;
            point = origin + s * ray.direction;
            depth = s * ray.direction.dot(camera.forward());
        }
        if (depth < hitDepth) {
            hitDepth = depth;
            hit = t;
            hitPoint = point;
        }
    }
    if (!hit) {
        return std::nullopt;
    }

    const core::PlaneCorners& corners = scene.corners();
    const std::uint32_t element = scene.triangleElements()[*hit];
    const std::uint32_t first = corners.offsets[element];
    const std::uint32_t count = corners.offsets[element + 1] - first;
    PlanePick pick;
    pick.element = corners.elements[element];

    // The element's plane: 2D coordinates in a frame of its first corners.
    const Eigen::Vector3d p0 = drawnAt(first);
    Eigen::Vector3d e1 = drawnAt(first + 1) - p0;
    const Eigen::Vector3d normal = e1.cross(drawnAt(first + count - 1) - p0);
    e1.normalize();
    const Eigen::Vector3d e2 = normal.normalized().cross(e1);
    const auto flat = [&](const Eigen::Vector3d& p) {
        return Eigen::Vector2d((p - p0).dot(e1), (p - p0).dot(e2));
    };
    const Eigen::Vector2d q = flat(hitPoint);
    if (count == 3) {
        Eigen::Matrix2d m;
        m.col(0) = flat(drawnAt(first + 1));
        m.col(1) = flat(drawnAt(first + 2));
        const double det = m.determinant();
        pick.xi = det != 0.0 ? Eigen::Vector2d(m.inverse() * q) : Eigen::Vector2d(1.0 / 3, 1.0 / 3);
    } else {
        std::array<Eigen::Vector2d, 4> p{};
        for (std::uint32_t k = 0; k < 4; ++k) {
            p.at(k) = flat(drawnAt(first + k));
        }
        pick.xi = quadLocal(p, q);
    }

    double nearest = std::numeric_limits<double>::infinity();
    for (std::uint32_t k = 0; k < count; ++k) {
        const double distance = (drawnAt(first + k) - hitPoint).norm();
        if (distance < nearest) {
            nearest = distance;
            pick.corner = static_cast<int>(k);
        }
    }
    pick.node = corners.nodes[first + static_cast<std::uint32_t>(pick.corner)];
    return pick;
}

} // namespace fem::render
