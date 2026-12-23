#include "solid_util.hpp"

#include <fem/core/mesh_surface.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/render/cut_scene.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <initializer_list>
#include <limits>
#include <span>
#include <utility>
#include <vector>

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

// Feature 028 (design §5.6): a quadratic 3D element as linear
// sub-elements over its nodes and a few points evaluated by its shape
// functions (the face and body centres a Hex20 lacks, the centres of the
// quadrilaterals of a Wedge15, the centre of the base of a Pyramid13).
// Sub-node k < nodeCount is node k; the others are evaluated.
struct SubElements
{
    int nodeCount = 0;
    std::vector<std::array<double, 3>> points;    // per evaluated sub-node, its reference point
    std::vector<std::vector<double>> weights;     // per evaluated sub-node, N_i there
    std::vector<std::vector<std::uint8_t>> cells; // Tet4, Pyramid5, Wedge6 or Hex8 order

    [[nodiscard]] std::size_t subNodeCount() const noexcept
    {
        return static_cast<std::size_t>(nodeCount) + points.size();
    }
};

SubElements buildSubElements(core::ElementType type)
{
    SubElements sub;
    const core::ElementTypeInfo& info = core::elementTypeInfo(type);
    sub.nodeCount = info.nodeCount;
    const auto reference = core::referenceNodeCoordinates(type);
    using Point = Eigen::Vector3d;
    const auto nodePoint = [&](std::size_t k) {
        return Point(reference[k][0], reference[k][1], reference[k][2]);
    };
    // The sub-node at reference point p: a node, else an evaluated point.
    const auto at = [&](const Point& p) -> std::uint8_t {
        constexpr double kTolerance = 1e-9;
        for (std::size_t k = 0; k < reference.size(); ++k) {
            if ((nodePoint(k) - p).norm() <= kTolerance) {
                return static_cast<std::uint8_t>(k);
            }
        }
        for (std::size_t k = 0; k < sub.points.size(); ++k) {
            if ((Point(sub.points[k][0], sub.points[k][1], sub.points[k][2]) - p).norm() <=
                kTolerance) {
                return static_cast<std::uint8_t>(reference.size() + k);
            }
        }
        sub.points.push_back({p.x(), p.y(), p.z()});
        core::ShapeValues shape;
        core::evaluateShape(type, sub.points.back(), shape);
        sub.weights.emplace_back(shape.n.begin(), shape.n.begin() + shape.count);
        return static_cast<std::uint8_t>(reference.size() + sub.points.size() - 1);
    };
    const auto cell = [&](std::initializer_list<Point> points) {
        std::vector<std::uint8_t> nodes;
        for (const Point& p : points) {
            nodes.push_back(at(p));
        }
        sub.cells.push_back(std::move(nodes));
    };
    const auto mid = [](const Point& a, const Point& b) { return Point(0.5 * (a + b)); };

    switch (info.family) {
    case core::ElementFamily::Tetrahedron: {
        // Tet10: 8 Tet4, four at the corners and four round the diagonal of
        // the inner octahedron from the middle of 0-1 to that of 2-3.
        const Point v0 = nodePoint(0);
        const Point v1 = nodePoint(1);
        const Point v2 = nodePoint(2);
        const Point v3 = nodePoint(3);
        const Point m01 = mid(v0, v1);
        const Point m02 = mid(v0, v2);
        const Point m03 = mid(v0, v3);
        const Point m12 = mid(v1, v2);
        const Point m13 = mid(v1, v3);
        const Point m23 = mid(v2, v3);
        cell({v0, m01, m02, m03});
        cell({m01, v1, m12, m13});
        cell({m02, m12, v2, m23});
        cell({m03, m13, m23, v3});
        cell({m01, m23, m02, m12});
        cell({m01, m23, m12, m13});
        cell({m01, m23, m13, m03});
        cell({m01, m23, m03, m02});
        break;
    }
    case core::ElementFamily::Hexahedron: {
        // Hex20, Hex27: 8 Hex8 on the 3 x 3 x 3 grid of the reference cube.
        const auto g = [](int i, int j, int k) { return Point(-1.0 + i, -1.0 + j, -1.0 + k); };
        for (int c = 0; c < 2; ++c) {
            for (int b = 0; b < 2; ++b) {
                for (int a = 0; a < 2; ++a) {
                    cell({g(a, b, c), g(a + 1, b, c), g(a + 1, b + 1, c), g(a, b + 1, c),
                          g(a, b, c + 1), g(a + 1, b, c + 1), g(a + 1, b + 1, c + 1),
                          g(a, b + 1, c + 1)});
                }
            }
        }
        break;
    }
    case core::ElementFamily::Wedge: {
        // Wedge15, Wedge18: 4 triangles in each of 2 layers, 8 Wedge6.
        const auto t = [](int i, int j, int layer) {
            return Point(0.5 * i, 0.5 * j, -1.0 + layer);
        };
        const std::array<std::array<std::array<int, 2>, 3>, 4> triangles = {{
            {{{0, 0}, {1, 0}, {0, 1}}},
            {{{1, 0}, {2, 0}, {1, 1}}},
            {{{0, 1}, {1, 1}, {0, 2}}},
            {{{1, 0}, {1, 1}, {0, 1}}},
        }};
        for (int layer = 0; layer < 2; ++layer) {
            for (const auto& tri : triangles) {
                cell({t(tri[0][0], tri[0][1], layer), t(tri[1][0], tri[1][1], layer),
                      t(tri[2][0], tri[2][1], layer), t(tri[0][0], tri[0][1], layer + 1),
                      t(tri[1][0], tri[1][1], layer + 1), t(tri[2][0], tri[2][1], layer + 1)});
            }
        }
        break;
    }
    case core::ElementFamily::Pyramid: {
        // Pyramid13, Pyramid14: 6 Pyramid5 (four on the base, one at the
        // apex, one upside down on the centre of the base) and 4 Tet4. The
        // centre of the base is node 13 of a Pyramid14 (found by `at`),
        // an evaluated point of a Pyramid13.
        const std::array<Point, 4> v = {nodePoint(0), nodePoint(1), nodePoint(2), nodePoint(3)};
        const Point apex = nodePoint(4);
        const Point centre = 0.25 * (v[0] + v[1] + v[2] + v[3]);
        std::array<Point, 4> m{};    // middles of the base sides k to k + 1
        std::array<Point, 4> side{}; // middles of the edges from vertex k to the apex
        for (std::size_t k = 0; k < 4; ++k) {
            m.at(k) = mid(v.at(k), v.at((k + 1) % 4));
            side.at(k) = mid(v.at(k), apex);
        }
        cell({v[0], m[0], centre, m[3], side[0]});
        cell({m[0], v[1], m[1], centre, side[1]});
        cell({centre, m[1], v[2], m[2], side[2]});
        cell({m[3], centre, m[2], v[3], side[3]});
        cell({side[0], side[1], side[2], side[3], apex});
        cell({side[0], side[3], side[2], side[1], centre});
        for (std::size_t k = 0; k < 4; ++k) {
            cell({m.at(k), side.at(k), side.at((k + 1) % 4), centre});
        }
        break;
    }
    default:
        break;
    }
    return sub;
}

// The sub-elements of a quadratic 3D type; nullptr for the others (cut as a
// whole, by their corners).
const SubElements* subElementsOf(core::ElementType type)
{
    static const std::array<SubElements, core::kElementTypeCount> tables = [] {
        std::array<SubElements, core::kElementTypeCount> all{};
        for (const core::ElementType t : core::allElementTypes()) {
            const core::ElementTypeInfo& info = core::elementTypeInfo(t);
            if (info.dimension == 3 && core::hasQuadraticFaces(t)) {
                all.at(static_cast<std::size_t>(t)) = buildSubElements(t);
            }
        }
        return all;
    }();
    const SubElements& sub = tables.at(static_cast<std::size_t>(type));
    return sub.cells.empty() ? nullptr : &sub;
}

// A cut vertex's ends: sub-nodes at and above this are evaluated points.
constexpr std::uint32_t kLocalEvaluated = 0x100U;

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

// Nodes and evaluated points of an element: 27 at most (Hex20, Hex27).
constexpr std::size_t kMaxSubNodes = 27;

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
                const core::ElementType type = mesh.elementType(corners.elements[out.position]);
                // Feature 028: the sub-elements of a quadratic element with
                // values at all its nodes; else the element by its corners.
                const SubElements* sub = subElementsOf(type);
                if (sub != nullptr && std::cmp_not_equal(nodes.size(), sub->nodeCount)) {
                    sub = nullptr;
                }
                if (sub == nullptr && nodes.size() > 8) {
                    continue;
                }
                const std::size_t subNodes = sub != nullptr ? sub->subNodeCount() : nodes.size();
                std::array<double, kMaxSubNodes> d{};
                std::array<Eigen::Vector3d, kMaxSubNodes> p{};
                std::array<Eigen::Vector3d, kMaxSubNodes> u{};
                std::array<core::NodeIndex, kMaxSubNodes> ids{};
                for (std::size_t k = 0; k < nodes.size(); ++k) {
                    p.at(k) = mesh.nodeCoordinates(nodes[k]);
                    d.at(k) = (p.at(k) - plane.point).dot(plane.normal);
                    const auto n = static_cast<std::size_t>(nodes[k]);
                    u.at(k) = n < result.displacements.size() ? result.displacements[n]
                                                              : Eigen::Vector3d::Zero();
                    ids.at(k) = nodes[k];
                }
                for (std::size_t k = nodes.size(); k < subNodes; ++k) {
                    // An evaluated point: after every node in the choice of
                    // the diagonals, so that neighbours agree.
                    const std::vector<double>& w = sub->weights[k - nodes.size()];
                    p.at(k).setZero();
                    u.at(k).setZero();
                    for (std::size_t j = 0; j < nodes.size(); ++j) {
                        p.at(k) += w[j] * p.at(j);
                        u.at(k) += w[j] * u.at(j);
                    }
                    d.at(k) = (p.at(k) - plane.point).dot(plane.normal);
                    ids.at(k) = std::numeric_limits<core::NodeIndex>::max() -
                                static_cast<core::NodeIndex>(k);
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
                // Marching tetrahedra in each cell (the element itself, or
                // each of its sub-elements).
                std::array<std::uint8_t, 8> whole{};
                for (std::size_t k = 0; k < whole.size(); ++k) {
                    whole.at(k) = static_cast<std::uint8_t>(k);
                }
                const std::size_t cellCount = sub != nullptr ? sub->cells.size() : 1;
                for (std::size_t cell = 0; cell < cellCount; ++cell) {
                    const std::span<const std::uint8_t> map =
                        sub != nullptr ? std::span<const std::uint8_t>(sub->cells[cell])
                                       : std::span<const std::uint8_t>(whole.data(), nodes.size());
                    std::array<core::NodeIndex, 8> cellIds{};
                    for (std::size_t k = 0; k < map.size(); ++k) {
                        cellIds.at(k) = ids.at(map[k]);
                    }
                    std::array<Tet, 6> tets{};
                    const int tetCount = splitIntoTets(
                        std::span<const core::NodeIndex>(cellIds.data(), map.size()), tets);
                    for (int t = 0; t < tetCount; ++t) {
                        const Tet& tet = tets.at(static_cast<std::size_t>(t));
                        std::array<std::uint8_t, 4> in{};
                        std::array<std::uint8_t, 4> outside{};
                        int inCount = 0;
                        int outCount = 0;
                        for (const std::uint8_t local : tet) {
                            const std::uint8_t k = map[local];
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
                }
                // The ends of the vertices that are evaluated points.
                for (std::array<std::uint32_t, 2>& pair : out.corners) {
                    for (std::uint32_t& end : pair) {
                        if (end >= nodes.size()) {
                            end =
                                kLocalEvaluated + (end - static_cast<std::uint32_t>(nodes.size()));
                        }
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
        // Feature 028: an evaluated point once per element.
        std::array<std::uint32_t, kMaxSubNodes> pointOf{};
        pointOf.fill(kNoCorner);
        const auto endOf = [&](std::uint32_t end) {
            if (end < kLocalEvaluated) {
                return first + end;
            }
            const std::uint32_t k = end - kLocalEvaluated;
            if (pointOf.at(k) == kNoCorner) {
                pointOf.at(k) = static_cast<std::uint32_t>(scene->m_points.size());
                scene->m_points.push_back({.firstCorner = first,
                                           .type = mesh.elementType(corners.elements[c.position]),
                                           .point = static_cast<std::uint8_t>(k)});
            }
            return kEvaluatedCorner | pointOf.at(k);
        };
        for (const std::array<std::uint32_t, 2>& pair : c.corners) {
            scene->m_corners.push_back({endOf(pair[0]), endOf(pair[1])});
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
    const auto cornerValue = [&](std::uint32_t c) {
        return c < field.values.size() ? field.values[c] : std::numeric_limits<float>::quiet_NaN();
    };
    // Feature 028: an evaluated point of a quadratic element from its nodes.
    const auto points = scene.evaluatedPoints();
    const auto valueAt = [&](std::uint32_t c) {
        if ((c & kEvaluatedCorner) == 0U) {
            return cornerValue(c);
        }
        const std::uint32_t index = c & ~kEvaluatedCorner;
        if (index >= points.size()) {
            return std::numeric_limits<float>::quiet_NaN();
        }
        const CutPoint& point = points[index];
        const SubElements* sub = subElementsOf(point.type);
        if (sub == nullptr || point.point >= sub->weights.size()) {
            return std::numeric_limits<float>::quiet_NaN();
        }
        const std::vector<double>& w = sub->weights[point.point];
        double sum = 0.0;
        for (std::size_t j = 0; j < w.size(); ++j) {
            if (w[j] != 0.0) {
                sum += w[j] * cornerValue(point.firstCorner + static_cast<std::uint32_t>(j));
            }
        }
        return static_cast<float>(sum);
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
