#include "solid_util.hpp"

#include <fem/render/cut_scene.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <algorithm>
#include <cstddef>
#include <limits>
#include <span>
#include <utility>

namespace fem::render {

using detail::toFloats;
using detail::toVector;

namespace {

using Tet = std::array<std::uint8_t, 4>;

// Hex8 (Gmsh numbering): six tetrahedra around the diagonal 0-6 (Kuhn).
constexpr std::array<Tet, 6> kHexTets = {{
    {0, 1, 2, 6},
    {0, 1, 5, 6},
    {0, 3, 2, 6},
    {0, 3, 7, 6},
    {0, 4, 5, 6},
    {0, 4, 7, 6},
}};

// The tetrahedra of an element with `count` corners (nodes: their global
// indices). Wedge6 and Pyramid5 split their quadrilaterals by the diagonal
// through the smallest node, so that neighbours agree.
int splitIntoTets(std::span<const core::NodeIndex> nodes, std::array<Tet, 6>& tets)
{
    switch (nodes.size()) {
    case 4:
        tets[0] = {0, 1, 2, 3};
        return 1;
    case 5:
        if (std::min(nodes[0], nodes[2]) < std::min(nodes[1], nodes[3])) {
            tets[0] = {0, 1, 2, 4};
            tets[1] = {0, 2, 3, 4};
        } else {
            tets[0] = {0, 1, 3, 4};
            tets[1] = {1, 2, 3, 4};
        }
        return 2;
    case 6: {
        // a0 is the smallest node; its triangle is the "bottom" a, the
        // other the "top" b (b_k above a_k).
        const auto m = static_cast<std::uint8_t>(
            std::distance(nodes.begin(), std::ranges::min_element(nodes)));
        const std::uint8_t k = m % 3;
        const std::uint8_t bottom = m < 3 ? 0 : 3;
        const std::uint8_t top = m < 3 ? 3 : 0;
        const std::array<std::uint8_t, 3> a = {static_cast<std::uint8_t>(bottom + k),
                                               static_cast<std::uint8_t>(bottom + (k + 1) % 3),
                                               static_cast<std::uint8_t>(bottom + (k + 2) % 3)};
        const std::array<std::uint8_t, 3> b = {static_cast<std::uint8_t>(top + k),
                                               static_cast<std::uint8_t>(top + (k + 1) % 3),
                                               static_cast<std::uint8_t>(top + (k + 2) % 3)};
        tets[0] = {a[0], b[0], b[1], b[2]};
        if (std::min(nodes[a[1]], nodes[b[2]]) < std::min(nodes[a[2]], nodes[b[1]])) {
            tets[1] = {a[0], a[1], a[2], b[2]};
            tets[2] = {a[0], a[1], b[2], b[1]};
        } else {
            tets[1] = {a[0], a[1], a[2], b[1]};
            tets[2] = {a[0], a[2], b[2], b[1]};
        }
        return 3;
    }
    case 8:
        tets = kHexTets;
        return 6;
    default:
        return 0;
    }
}

// The section of one element.
struct ElementCut
{
    std::uint32_t position = 0;
    std::vector<PlaneVertex> vertices;
    std::vector<std::array<std::uint32_t, 2>> corners; // local corners
    std::vector<float> weights;
    std::vector<std::array<std::uint8_t, 2>> keys; // the edge of each vertex
    std::vector<std::uint32_t> triangles;          // local vertices
    std::vector<std::uint32_t> edges;
};

constexpr std::size_t kCancelGrain = 1024;

bool cancelled(const std::atomic<bool>* cancel)
{
    return cancel != nullptr && cancel->load(std::memory_order_relaxed);
}

} // namespace

std::shared_ptr<const CutScene> buildCutScene(const core::StaticResult& result,
                                              const core::SolidCorners& corners,
                                              const CutPlane& plane,
                                              const std::atomic<bool>* cancel)
{
    auto scene = std::make_shared<CutScene>();
    scene->m_plane = plane;
    if (!result.mesh || corners.count() == 0) {
        scene->m_section = PlaneScene::fromParts(Eigen::Vector3d::Zero(), {}, {}, {}, {});
        return scene;
    }
    const core::Mesh& mesh = *result.mesh;
    const Eigen::Vector3d origin = detail::boxCentre(mesh, corners.nodes);
    const std::size_t elementCount = corners.elements.size();
    const auto distanceOf = [&](core::NodeIndex node) {
        return (mesh.nodeCoordinates(node) - plane.point).dot(plane.normal);
    };

    // The elements whose corners lie on both sides.
    std::vector<std::uint8_t> crossing(elementCount, 0);
    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, elementCount, kCancelGrain),
                      [&](const tbb::blocked_range<std::size_t>& range) {
                          if (cancelled(cancel)) {
                              return;
                          }
                          for (std::size_t p = range.begin(); p != range.end(); ++p) {
                              bool positive = false;
                              bool other = false;
                              for (std::uint32_t c = corners.offsets[p]; c < corners.offsets[p + 1];
                                   ++c) {
                                  (distanceOf(corners.nodes[c]) > 0.0 ? positive : other) = true;
                              }
                              crossing[p] = positive && other ? 1 : 0;
                          }
                      });
    if (cancelled(cancel)) {
        return nullptr;
    }
    std::vector<std::uint32_t> cut;
    for (std::size_t p = 0; p < elementCount; ++p) {
        if (crossing[p] != 0) {
            cut.push_back(static_cast<std::uint32_t>(p));
        }
    }

    // Marching tetrahedra in each cut element.
    std::vector<ElementCut> cuts(cut.size());
    tbb::parallel_for(
        tbb::blocked_range<std::size_t>(0, cut.size(), 64),
        [&](const tbb::blocked_range<std::size_t>& range) {
            if (cancelled(cancel)) {
                return;
            }
            for (std::size_t i = range.begin(); i != range.end(); ++i) {
                ElementCut& out = cuts[i];
                out.position = cut[i];
                const std::uint32_t first = corners.offsets[out.position];
                const std::span<const core::NodeIndex> nodes(
                    corners.nodes.data() + first, corners.offsets[out.position + 1] - first);
                std::array<double, 8> d{};
                std::array<Eigen::Vector3d, 8> p{};
                std::array<Eigen::Vector3d, 8> u{};
                for (std::size_t k = 0; k < nodes.size(); ++k) {
                    p.at(k) = mesh.nodeCoordinates(nodes[k]);
                    d.at(k) = (p.at(k) - plane.point).dot(plane.normal);
                    const auto n = static_cast<std::size_t>(nodes[k]);
                    u.at(k) = n < result.displacements.size() ? result.displacements[n]
                                                              : Eigen::Vector3d::Zero();
                }
                // The vertex on the edge a-b (a on the positive side), shared
                // by the tetrahedra of the element.
                const auto vertexOn = [&](std::uint8_t a, std::uint8_t b) {
                    double w = d.at(a) / (d.at(a) - d.at(b));
                    std::array<std::uint8_t, 2> key{};
                    if (!(w > 0.0)) {
                        key = {a, a};
                        w = 0.0;
                    } else if (!(w < 1.0)) {
                        key = {b, b};
                        w = 0.0;
                    } else if (a < b) {
                        key = {a, b};
                    } else {
                        key = {b, a};
                        w = 1.0 - w;
                    }
                    for (std::size_t v = 0; v < out.keys.size(); ++v) {
                        if (out.keys[v] == key) {
                            return static_cast<std::uint32_t>(v);
                        }
                    }
                    const auto ws = static_cast<float>(w);
                    const Eigen::Vector3d position =
                        (1.0 - w) * p.at(key[0]) + w * p.at(key[1]) - origin;
                    const Eigen::Vector3d displacement =
                        (1.0 - w) * u.at(key[0]) + w * u.at(key[1]);
                    out.keys.push_back(key);
                    out.vertices.push_back(
                        {.position = toFloats(position), .displacement = toFloats(displacement)});
                    out.corners.push_back({key[0], key[1]});
                    out.weights.push_back(ws);
                    return static_cast<std::uint32_t>(out.keys.size() - 1);
                };
                const auto triangle = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
                    if (a != b && b != c && a != c) {
                        out.triangles.insert(out.triangles.end(), {a, b, c});
                    }
                };
                std::array<Tet, 6> tets{};
                const int tetCount = splitIntoTets(nodes, tets);
                for (int t = 0; t < tetCount; ++t) {
                    const Tet& tet = tets.at(static_cast<std::size_t>(t));
                    std::array<std::uint8_t, 4> in{};
                    std::array<std::uint8_t, 4> outside{};
                    int inCount = 0;
                    int outCount = 0;
                    for (const std::uint8_t k : tet) {
                        if (d.at(k) > 0.0) {
                            in.at(inCount++) = k;
                        } else {
                            outside.at(outCount++) = k;
                        }
                    }
                    if (inCount == 1 || inCount == 3) {
                        // One corner alone on its side: a triangle.
                        const bool single = inCount == 1;
                        const std::uint8_t lone = single ? in[0] : outside[0];
                        const auto& rest = single ? outside : in;
                        triangle(vertexOn(lone, rest[0]), vertexOn(lone, rest[1]),
                                 vertexOn(lone, rest[2]));
                    } else if (inCount == 2) {
                        const std::uint32_t v0 = vertexOn(in[0], outside[0]);
                        const std::uint32_t v1 = vertexOn(in[0], outside[1]);
                        const std::uint32_t v2 = vertexOn(in[1], outside[1]);
                        const std::uint32_t v3 = vertexOn(in[1], outside[0]);
                        triangle(v0, v1, v2);
                        triangle(v0, v2, v3);
                    }
                }
                // The outline: the triangle sides seen once.
                std::vector<std::array<std::uint32_t, 2>> sides;
                sides.reserve(out.triangles.size());
                for (std::size_t t = 0; t + 2 < out.triangles.size(); t += 3) {
                    for (std::size_t k = 0; k < 3; ++k) {
                        const std::uint32_t a = out.triangles[t + k];
                        const std::uint32_t b = out.triangles[t + (k + 1) % 3];
                        sides.push_back({std::min(a, b), std::max(a, b)});
                    }
                }
                std::ranges::sort(sides);
                for (std::size_t s = 0; s < sides.size();) {
                    std::size_t e = s + 1;
                    while (e < sides.size() && sides[e] == sides[s]) {
                        ++e;
                    }
                    if (e - s == 1) {
                        out.edges.insert(out.edges.end(), {sides[s][0], sides[s][1]});
                    }
                    s = e;
                }
            }
        });
    if (cancelled(cancel)) {
        return nullptr;
    }

    // Concatenated in the order of the elements.
    std::vector<PlaneVertex> vertices;
    std::vector<std::uint32_t> triangles;
    std::vector<std::uint32_t> edges;
    std::vector<std::uint32_t> triangleElements;
    scene->m_cutCornerOffsets.push_back(0U);
    for (const ElementCut& c : cuts) {
        if (c.triangles.empty()) {
            continue;
        }
        const auto base = static_cast<std::uint32_t>(vertices.size());
        const std::uint32_t first = corners.offsets[c.position];
        vertices.insert(vertices.end(), c.vertices.begin(), c.vertices.end());
        for (const std::array<std::uint32_t, 2>& pair : c.corners) {
            scene->m_corners.push_back({first + pair[0], first + pair[1]});
        }
        scene->m_weights.insert(scene->m_weights.end(), c.weights.begin(), c.weights.end());
        for (const std::uint32_t v : c.triangles) {
            triangles.push_back(base + v);
        }
        triangleElements.insert(triangleElements.end(), c.triangles.size() / 3, c.position);
        for (const std::uint32_t v : c.edges) {
            edges.push_back(base + v);
        }
        // For pickCut.
        scene->m_cutPositions.push_back(c.position);
        scene->m_cutElements.push_back(corners.elements[c.position]);
        scene->m_cutFirstCorners.push_back(first);
        for (std::uint32_t k = first; k < corners.offsets[c.position + 1]; ++k) {
            const core::NodeIndex node = corners.nodes[k];
            const auto n = static_cast<std::size_t>(node);
            scene->m_cutNodes.push_back(node);
            scene->m_cutPoints.push_back({.position = toFloats(mesh.nodeCoordinates(node) - origin),
                                          .displacement = toFloats(n < result.displacements.size()
                                                                       ? result.displacements[n]
                                                                       : Eigen::Vector3d::Zero())});
        }
        scene->m_cutCornerOffsets.push_back(static_cast<std::uint32_t>(scene->m_cutNodes.size()));
    }
    scene->m_section = PlaneScene::fromParts(origin, std::move(vertices), std::move(triangles),
                                             std::move(edges), std::move(triangleElements));
    return scene;
}

std::shared_ptr<const std::vector<float>> cutValues(const CutScene& scene,
                                                    const core::SolidField& field)
{
    const auto corners = scene.corners();
    const auto weights = scene.weights();
    auto values = std::make_shared<std::vector<float>>(corners.size(),
                                                       std::numeric_limits<float>::quiet_NaN());
    const auto valueAt = [&](std::uint32_t c) {
        return c < field.values.size() ? field.values[c] : std::numeric_limits<float>::quiet_NaN();
    };
    for (std::size_t v = 0; v < corners.size(); ++v) {
        const float w = weights[v];
        const auto [a, b] = corners[v];
        if (w == 0.0F || a == b) {
            (*values)[v] = valueAt(a);
        } else if (w == 1.0F) {
            (*values)[v] = valueAt(b);
        } else {
            (*values)[v] = (1.0F - w) * valueAt(a) + w * valueAt(b);
        }
    }
    return values;
}

std::optional<SolidPick> pickCut(const CutScene& scene, double scale, const Camera& camera,
                                 const Vec2& pixel)
{
    if (scene.empty()) {
        return std::nullopt;
    }
    const PlaneScene& section = scene.section();
    const auto hit = detail::nearestTriangle(
        section, scale, camera, pixel, [](std::size_t, const detail::RayHit&) { return true; });
    if (!hit) {
        return std::nullopt;
    }
    const std::uint32_t position = section.triangleElements()[hit->triangle];
    const auto found = std::ranges::lower_bound(scene.m_cutPositions, position);
    if (found == scene.m_cutPositions.end() || *found != position) {
        return std::nullopt;
    }
    const auto i = static_cast<std::size_t>(std::distance(scene.m_cutPositions.begin(), found));
    SolidPick pick;
    pick.element = scene.m_cutElements[i];
    pick.point = hit->drawn + section.origin();
    double nearest = std::numeric_limits<double>::infinity();
    for (std::uint32_t k = scene.m_cutCornerOffsets[i]; k < scene.m_cutCornerOffsets[i + 1]; ++k) {
        const PlaneVertex& v = scene.m_cutPoints[k];
        const double distance =
            (toVector(v.position) + scale * toVector(v.displacement) - hit->drawn).norm();
        if (distance < nearest) {
            nearest = distance;
            pick.corner = static_cast<int>(k - scene.m_cutCornerOffsets[i]);
            pick.node = scene.m_cutNodes[k];
        }
    }
    return pick;
}

} // namespace fem::render
