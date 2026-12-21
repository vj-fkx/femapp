#include "solid_util.hpp"

#include <fem/core/mesh_surface.hpp>
#include <fem/render/solid_scene.hpp>

#include <algorithm>
#include <cstddef>
#include <limits>

namespace fem::render {

using detail::toFloats;
using detail::toVector;

std::shared_ptr<const SolidScene> buildSolidScene(const core::StaticResult& result,
                                                  const core::SolidCorners& corners)
{
    auto scene = std::make_shared<SolidScene>();
    scene->m_corners = corners;
    if (!result.mesh || corners.count() == 0) {
        scene->m_surface = PlaneScene::fromParts(Eigen::Vector3d::Zero(), {}, {}, {}, {});
        return scene;
    }
    const core::Mesh& mesh = *result.mesh;
    const Eigen::Vector3d origin = detail::boxCentre(mesh, corners.nodes);

    // REQ-025-22: the outer faces of the elements with a result only.
    const auto elementCount = static_cast<std::size_t>(mesh.elementCount());
    std::vector<bool> include(elementCount, false);
    std::vector<std::uint32_t> positionOf(elementCount, std::numeric_limits<std::uint32_t>::max());
    for (std::size_t p = 0; p < corners.elements.size(); ++p) {
        const auto e = static_cast<std::size_t>(corners.elements[p]);
        include[e] = true;
        positionOf[e] = static_cast<std::uint32_t>(p);
    }
    const core::MeshSurface surface = core::extractSurface(mesh, &include);

    std::vector<PlaneVertex> vertices;
    std::vector<std::uint32_t> vertexCorners;
    std::vector<std::uint32_t> triangles;
    std::vector<std::uint32_t> edges;
    std::vector<std::uint32_t> triangleElements;
    vertices.reserve(surface.faces3d.size() * 4);
    vertexCorners.reserve(surface.faces3d.size() * 4);
    triangles.reserve(surface.faces3d.size() * 6);
    edges.reserve(surface.faces3d.size() * 8);
    triangleElements.reserve(surface.faces3d.size() * 2);
    for (const core::SurfaceFace& face : surface.faces3d) {
        const std::uint32_t position = positionOf[static_cast<std::size_t>(face.element)];
        if (position == std::numeric_limits<std::uint32_t>::max()) {
            continue;
        }
        const std::uint32_t firstCorner = corners.offsets[position];
        const std::uint32_t cornerCount = corners.offsets[position + 1] - firstCorner;
        const auto first = static_cast<std::uint32_t>(vertices.size());
        for (std::size_t k = 0; k < face.nodeCount; ++k) {
            const core::NodeIndex node = face.nodes.at(k);
            // The element corner of this face corner, by its node.
            std::uint32_t local = 0;
            while (local + 1 < cornerCount && corners.nodes[firstCorner + local] != node) {
                ++local;
            }
            const auto n = static_cast<std::size_t>(node);
            const Eigen::Vector3d u =
                n < result.displacements.size() ? result.displacements[n] : Eigen::Vector3d::Zero();
            vertices.push_back({.position = toFloats(mesh.nodeCoordinates(node) - origin),
                                .displacement = toFloats(u)});
            vertexCorners.push_back(firstCorner + local);
        }
        const std::uint32_t count = face.nodeCount;
        for (std::uint32_t k = 1; k + 1 < count; ++k) {
            triangles.insert(triangles.end(), {first, first + k, first + k + 1});
            triangleElements.push_back(position);
        }
        for (std::uint32_t k = 0; k < count; ++k) {
            edges.insert(edges.end(), {first + k, first + (k + 1) % count});
        }
    }
    scene->m_surface = PlaneScene::fromParts(origin, std::move(vertices), std::move(triangles),
                                             std::move(edges), std::move(triangleElements));
    scene->m_vertexCorners = std::move(vertexCorners);
    return scene;
}

std::shared_ptr<const std::vector<float>> solidValues(const SolidScene& scene,
                                                      const core::SolidField& field)
{
    const auto map = scene.vertexCorners();
    auto values =
        std::make_shared<std::vector<float>>(map.size(), std::numeric_limits<float>::quiet_NaN());
    for (std::size_t v = 0; v < map.size(); ++v) {
        if (map[v] < field.values.size()) {
            (*values)[v] = field.values[map[v]];
        }
    }
    return values;
}

std::optional<SolidPick> pickSolid(const SolidScene& scene, double scale, const Camera& camera,
                                   const Vec2& pixel, const std::optional<CutPlane>& clip)
{
    if (scene.empty()) {
        return std::nullopt;
    }
    const PlaneScene& surface = scene.surface();
    const auto vertices = surface.vertices();
    const auto triangles = surface.triangles();
    const auto hit = detail::nearestTriangle(
        surface, scale, camera, pixel, [&](std::size_t t, const detail::RayHit& h) {
            if (!clip) {
                return true;
            }
            // REQ-025-23: the removed side, by the undeformed position.
            const Eigen::Vector3d a = toVector(vertices[triangles[3 * t]].position);
            const Eigen::Vector3d b = toVector(vertices[triangles[3 * t + 1]].position);
            const Eigen::Vector3d c = toVector(vertices[triangles[3 * t + 2]].position);
            const Eigen::Vector3d model =
                (1.0 - h.u - h.v) * a + h.u * b + h.v * c + surface.origin();
            return (model - clip->point).dot(clip->normal) <= 0.0;
        });
    if (!hit) {
        return std::nullopt;
    }

    const core::SolidCorners& corners = scene.corners();
    const std::uint32_t position = surface.triangleElements()[hit->triangle];
    const std::uint32_t first = corners.offsets[position];
    SolidPick pick;
    pick.element = corners.elements[position];
    pick.point = hit->drawn + surface.origin();

    // The nearest corner among those of the element on the surface.
    const auto map = scene.vertexCorners();
    const auto elementsOf = surface.triangleElements();
    double nearest = std::numeric_limits<double>::infinity();
    std::uint32_t corner = first;
    for (std::size_t t = 0; t < elementsOf.size(); ++t) {
        if (elementsOf[t] != position) {
            continue;
        }
        for (std::size_t k = 0; k < 3; ++k) {
            const PlaneVertex& v = vertices[triangles[3 * t + k]];
            const double distance =
                (toVector(v.position) + scale * toVector(v.displacement) - hit->drawn).norm();
            if (distance < nearest) {
                nearest = distance;
                corner = map[triangles[3 * t + k]];
            }
        }
    }
    pick.corner = static_cast<int>(corner - first);
    pick.node = corners.nodes[corner];
    return pick;
}

} // namespace fem::render
