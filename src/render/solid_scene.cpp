#include "detail/adaptive_levels.hpp"
#include "detail/quadratic_faces.hpp"
#include "solid_util.hpp"

#include <fem/core/mesh_surface.hpp>
#include <fem/render/solid_scene.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <span>
#include <utility>

namespace fem::render {

using detail::toFloats;
using detail::toVector;

std::shared_ptr<const SolidScene> buildSolidScene(const core::StaticResult& result,
                                                  const core::SolidCorners& corners, int level)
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
    const auto& faces = surface.faces3d;
    const auto displacementOf = [&](core::NodeIndex node) {
        const auto n = static_cast<std::size_t>(node);
        return n < result.displacements.size() ? result.displacements[n] : Eigen::Vector3d::Zero();
    };

    // Feature 028: a face is subdivided when its element is quadratic with
    // values at all its nodes.
    std::vector<core::ElementType> faceTypes(faces.size(), core::ElementType::Tri3);
    std::size_t quadratic = 0;
    for (std::size_t f = 0; f < faces.size(); ++f) {
        const core::SurfaceFace& face = faces[f];
        const std::uint32_t position = positionOf[static_cast<std::size_t>(face.element)];
        const core::ElementType type = core::surfaceFaceType(face);
        if (position != std::numeric_limits<std::uint32_t>::max() &&
            detail::isQuadraticFace(type) &&
            std::cmp_equal(corners.offsets[position + 1] - corners.offsets[position],
                           mesh.elementNodes(face.element).size())) {
            faceTypes[f] = type;
            ++quadratic;
        }
    }
    // REQ-029-14, 15: the level of every quadratic face.
    std::vector<detail::FaceNodes> faceNodes;
    std::vector<std::uint32_t> faceOf(faces.size(), 0);
    faceNodes.reserve(quadratic);
    for (std::size_t f = 0; f < faces.size(); ++f) {
        if (!detail::isQuadraticFace(faceTypes[f])) {
            continue;
        }
        detail::FaceNodes nodes{.type = faceTypes[f]};
        const auto count = static_cast<std::size_t>(faces[f].nodeCount + faces[f].midCount);
        for (std::size_t k = 0; k < count; ++k) {
            nodes.nodes.at(k) = core::surfaceFaceNode(faces[f], k);
        }
        faceOf[f] = static_cast<std::uint32_t>(faceNodes.size());
        faceNodes.push_back(nodes);
    }
    const detail::FaceLevels levels =
        detail::resultLevels(faceNodes, mesh, result.displacements, origin, level);

    // The place of every face in the arrays, then the faces in parallel.
    struct Counts
    {
        std::uint32_t vertices = 0;
        std::uint32_t triangles = 0;
        std::uint32_t edges = 0;
        std::uint32_t faces = 0;
    };
    std::vector<Counts> first(faces.size() + 1);
    for (std::size_t f = 0; f < faces.size(); ++f) {
        Counts c;
        if (positionOf[static_cast<std::size_t>(faces[f].element)] !=
            std::numeric_limits<std::uint32_t>::max()) {
            if (detail::isQuadraticFace(faceTypes[f])) {
                const detail::FaceSubdivision& sub =
                    detail::faceSubdivision(faceTypes[f], levels.face[faceOf[f]]);
                c = {.vertices = static_cast<std::uint32_t>(sub.vertexCount()),
                     .triangles = static_cast<std::uint32_t>(sub.triangles.size()),
                     .edges = static_cast<std::uint32_t>(sub.outline.size()),
                     .faces = 1};
            } else {
                c = {.vertices = faces[f].nodeCount,
                     .triangles = static_cast<std::uint32_t>(faces[f].nodeCount - 2),
                     .edges = faces[f].nodeCount,
                     .faces = 0};
            }
        }
        first[f + 1] = {.vertices = first[f].vertices + c.vertices,
                        .triangles = first[f].triangles + c.triangles,
                        .edges = first[f].edges + c.edges,
                        .faces = first[f].faces + c.faces};
    }
    const Counts& total = first[faces.size()];
    std::vector<PlaneVertex> vertices(total.vertices);
    std::vector<std::uint32_t> vertexCorners(total.vertices, kNoCorner);
    std::vector<std::uint32_t> triangles(std::size_t{3} * total.triangles);
    std::vector<std::uint32_t> edges(std::size_t{2} * total.edges);
    std::vector<std::uint32_t> triangleElements(total.triangles);
    std::vector<QuadraticFace> quadraticFaces(total.faces);
    tbb::parallel_for(
        tbb::blocked_range<std::size_t>(0, faces.size(), 512),
        [&](const tbb::blocked_range<std::size_t>& range) {
            std::array<Eigen::Vector3d, 9> x{};
            std::array<Eigen::Vector3d, 9> u{};
            for (std::size_t f = range.begin(); f != range.end(); ++f) {
                const core::SurfaceFace& face = faces[f];
                const std::uint32_t position = positionOf[static_cast<std::size_t>(face.element)];
                if (position == std::numeric_limits<std::uint32_t>::max()) {
                    continue;
                }
                const Counts& at = first[f];
                const std::uint32_t firstCorner = corners.offsets[position];
                const std::uint32_t cornerCount = corners.offsets[position + 1] - firstCorner;
                PlaneVertex* vertex = vertices.data() + at.vertices;
                std::uint32_t* corner = vertexCorners.data() + at.vertices;
                std::uint32_t* triangle = triangles.data() + std::size_t{3} * at.triangles;
                std::uint32_t* edge = edges.data() + std::size_t{2} * at.edges;
                if (!detail::isQuadraticFace(faceTypes[f])) {
                    for (std::size_t k = 0; k < face.nodeCount; ++k) {
                        const core::NodeIndex node = face.nodes.at(k);
                        // The element corner of this face corner, by its node.
                        std::uint32_t local = 0;
                        while (local + 1 < cornerCount &&
                               corners.nodes[firstCorner + local] != node) {
                            ++local;
                        }
                        vertex[k] = {.position = toFloats(mesh.nodeCoordinates(node) - origin),
                                     .displacement = toFloats(displacementOf(node))};
                        corner[k] = firstCorner + local;
                    }
                    const std::uint32_t count = face.nodeCount;
                    for (std::uint32_t k = 1; k + 1 < count; ++k) {
                        *triangle++ = at.vertices;
                        *triangle++ = at.vertices + k;
                        *triangle++ = at.vertices + k + 1;
                        triangleElements[at.triangles + k - 1] = position;
                    }
                    for (std::uint32_t k = 0; k < count; ++k) {
                        *edge++ = at.vertices + k;
                        *edge++ = at.vertices + (k + 1) % count;
                    }
                    continue;
                }
                // REQ-028-20: the sub-vertices from the face's nodes.
                const int faceLevel = levels.face[faceOf[f]];
                const detail::FaceSubdivision& sub =
                    detail::faceSubdivision(faceTypes[f], faceLevel);
                const auto local = core::localFaceNodes(mesh.elementType(face.element), face.face);
                QuadraticFace& record = quadraticFaces[at.faces];
                record.firstVertex = at.vertices;
                record.type = faceTypes[f];
                record.level = static_cast<std::uint8_t>(faceLevel);
                std::array<int, 4> sideLevels{};
                for (std::size_t s = 0; s < face.nodeCount; ++s) {
                    sideLevels.at(s) = std::min(faceLevel, levels.edgeLevel(face.midNodes.at(s)));
                    record.sideLevels.at(s) = static_cast<std::uint8_t>(sideLevels.at(s));
                }
                const unsigned reversed = detail::reversedSides(
                    std::span<const core::NodeIndex>(face.nodes.data(), face.nodeCount));
                record.reversedSides = static_cast<std::uint8_t>(reversed);
                const auto n = static_cast<std::size_t>(sub.nodeCount);
                for (std::size_t k = 0; k < n; ++k) {
                    const core::NodeIndex node = core::surfaceFaceNode(face, k);
                    x.at(k) = mesh.nodeCoordinates(node) - origin;
                    u.at(k) = displacementOf(node);
                    record.corners.at(k) = firstCorner + local[k];
                }
                const std::span<const Eigen::Vector3d> xs(x.data(), n);
                const std::span<const Eigen::Vector3d> us(u.data(), n);
                for (std::size_t v = 0; v < sub.vertexCount(); ++v) {
                    vertex[v] = {.position = toFloats(detail::blend(sub, v, xs)),
                                 .displacement = toFloats(detail::blend(sub, v, us))};
                }
                // REQ-029-16: the sides on the polylines of their edges.
                detail::placeSides(
                    sub, xs, reversed, sideLevels,
                    [&](int v, const Eigen::Vector3d& p) { vertex[v].position = toFloats(p); });
                detail::placeSides(
                    sub, us, reversed, sideLevels,
                    [&](int v, const Eigen::Vector3d& p) { vertex[v].displacement = toFloats(p); });
                for (std::size_t v = 0; v < sub.vertexCount(); ++v) {
                    const int node = sub.vertexNodes[v];
                    corner[v] =
                        node >= 0 ? record.corners.at(static_cast<std::size_t>(node)) : kNoCorner;
                }
                for (std::size_t t = 0; t < sub.triangles.size(); ++t) {
                    for (const int k : sub.triangles[t]) {
                        *triangle++ = at.vertices + static_cast<std::uint32_t>(k);
                    }
                    triangleElements[at.triangles + t] = position;
                }
                const std::size_t sides = sub.outline.size();
                for (std::size_t k = 0; k < sides; ++k) {
                    *edge++ = at.vertices + static_cast<std::uint32_t>(sub.outline[k]);
                    *edge++ =
                        at.vertices + static_cast<std::uint32_t>(sub.outline[(k + 1) % sides]);
                }
            }
        });
    scene->m_surface = PlaneScene::fromParts(origin, std::move(vertices), std::move(triangles),
                                             std::move(edges), std::move(triangleElements),
                                             std::move(vertexCorners), std::move(quadraticFaces));
    return scene;
}

std::shared_ptr<const SolidScene> withDisplacements(const SolidScene& scene,
                                                    std::span<const Eigen::Vector3d> displacements)
{
    std::shared_ptr<const PlaneScene> surface =
        scene.m_surface ? withDisplacements(*scene.m_surface, scene.m_corners.nodes, displacements)
                        : nullptr;
    if (!surface) {
        return nullptr;
    }
    auto moved = std::make_shared<SolidScene>();
    moved->m_surface = std::move(surface);
    moved->m_corners = scene.m_corners;
    return moved;
}

std::shared_ptr<const std::vector<float>> solidValues(const SolidScene& scene,
                                                      const core::SolidField& field)
{
    if (!scene.surfacePtr()) {
        return std::make_shared<std::vector<float>>();
    }
    return vertexValues(scene.surface(), field.values);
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

    // The nearest node among those of the element on the surface.
    const auto map = scene.vertexCorners();
    const auto elementsOf = surface.triangleElements();
    double nearest = std::numeric_limits<double>::infinity();
    std::uint32_t corner = first;
    for (std::size_t t = 0; t < elementsOf.size(); ++t) {
        if (elementsOf[t] != position) {
            continue;
        }
        for (std::size_t k = 0; k < 3; ++k) {
            // REQ-028-21: the nodes, middle ones included (not the other
            // sub-vertices of a quadratic face).
            if (map[triangles[3 * t + k]] == kNoCorner) {
                continue;
            }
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
