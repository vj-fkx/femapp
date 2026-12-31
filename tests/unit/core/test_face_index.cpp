// Feature 025 T07: faces of 3D elements by their vertices (REQ-025-09,
// REQ-025-10) and the extension of a choice of faces by angle (REQ-025-09).
#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/mesh_surface.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

using fem::core::ElementIndex;
using fem::core::ElementType;
using fem::core::ExternalId;
using fem::core::FaceIndex;
using fem::core::FaceRef;
using fem::core::Mesh;
using fem::core::MeshBuilder;
using fem::core::MeshSurface;
using fem::core::NodeIndex;
using fem::core::SurfaceFace;

namespace {

using Vec3 = Eigen::Vector3d;

constexpr double kDegree = std::numbers::pi / 180.0;

Mesh build(const std::vector<Vec3>& nodes,
           const std::vector<std::pair<ElementType, std::vector<ExternalId>>>& elements)
{
    MeshBuilder builder;
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        REQUIRE(builder.addNode(static_cast<ExternalId>(i), nodes[i]).has_value());
    }
    ExternalId id = 1;
    for (const auto& [type, ids] : elements) {
        REQUIRE(builder.addElement(type, id++, ids).has_value());
    }
    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    return std::move(*mesh);
}

// The internal indices of nodes given by their ids.
std::vector<NodeIndex> nodesOf(const Mesh& mesh, const std::vector<ExternalId>& ids)
{
    std::vector<NodeIndex> nodes;
    for (const ExternalId id : ids) {
        const auto node = mesh.findNode(id);
        REQUIRE(node.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
        nodes.push_back(*node);
    }
    return nodes;
}

std::vector<NodeIndex> sorted(std::vector<NodeIndex> nodes)
{
    std::ranges::sort(nodes);
    return nodes;
}

// 2 x 2 x 2 unit hexahedra; node id i + 3 j + 9 k.
Mesh hexBlock()
{
    constexpr int kSide = 3;
    std::vector<Vec3> nodes;
    for (int k = 0; k < kSide; ++k) {
        for (int j = 0; j < kSide; ++j) {
            for (int i = 0; i < kSide; ++i) {
                nodes.emplace_back(i, j, k);
            }
        }
    }
    const auto at = [](int i, int j, int k) -> ExternalId { return i + kSide * (j + kSide * k); };
    std::vector<std::pair<ElementType, std::vector<ExternalId>>> elements;
    for (int k = 0; k < 2; ++k) {
        for (int j = 0; j < 2; ++j) {
            for (int i = 0; i < 2; ++i) {
                elements.emplace_back(
                    ElementType::Hex8,
                    std::vector<ExternalId>{at(i, j, k), at(i + 1, j, k), at(i + 1, j + 1, k),
                                            at(i, j + 1, k), at(i, j, k + 1), at(i + 1, j, k + 1),
                                            at(i + 1, j + 1, k + 1), at(i, j + 1, k + 1)});
            }
        }
    }
    return build(nodes, elements);
}

// A unit hexahedron with a pyramid on top, a tetrahedron against a side of
// the pyramid and a wedge against the side x = 1 of the hexahedron.
Mesh mixedMesh()
{
    const std::vector<Vec3> nodes = {
        {0, 0, 0}, {1, 0, 0}, {1, 1, 0},       {0, 1, 0},        {0, 0, 1},   {1, 0, 1},
        {1, 1, 1}, {0, 1, 1}, {0.5, 0.5, 1.5}, {0.5, -0.5, 1.2}, {2, 0, 0.5}, {2, 1, 0.5},
    };
    return build(nodes, {
                            {ElementType::Hex8, {0, 1, 2, 3, 4, 5, 6, 7}},
                            {ElementType::Pyramid5, {4, 5, 6, 7, 8}},
                            {ElementType::Tet4, {4, 5, 8, 9}},
                            {ElementType::Wedge6, {1, 5, 10, 2, 6, 11}},
                        });
}

Vec3 centroid(const Mesh& mesh, const std::vector<NodeIndex>& nodes)
{
    Vec3 sum = Vec3::Zero();
    for (const NodeIndex node : nodes) {
        sum += mesh.nodeCoordinates(node);
    }
    return sum / static_cast<double>(nodes.size());
}

Vec3 normalOf(const Mesh& mesh, const std::vector<NodeIndex>& nodes)
{
    const auto at = [&](std::size_t i) { return mesh.nodeCoordinates(nodes[i]); };
    return nodes.size() == 4 ? Vec3((at(2) - at(0)).cross(at(3) - at(1)))
                             : Vec3((at(1) - at(0)).cross(at(2) - at(0)));
}

// Every face of every 3D element, by reference.
std::vector<FaceRef> allFaces(const Mesh& mesh)
{
    std::vector<FaceRef> faces;
    for (ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const auto& info = fem::core::elementTypeInfo(mesh.elementType(e));
        if (info.dimension != 3) {
            continue;
        }
        const auto local = fem::core::elementFaces(info.family);
        for (std::size_t f = 0; f < local.size(); ++f) {
            faces.push_back({.element = e, .face = static_cast<std::uint8_t>(f)});
        }
    }
    return faces;
}

std::vector<NodeIndex> nodesOf(const SurfaceFace& face)
{
    return {face.nodes.begin(), face.nodes.begin() + face.nodeCount};
}

} // namespace

// REQ-025-09: a face is found from its vertices in any order.
TEST_CASE("face index finds a face in any vertex order", "[core][face_index]")
{
    const Mesh mesh = hexBlock();
    const FaceIndex index(mesh);
    const auto bottom = nodesOf(mesh, {0, 1, 4, 3}); // z = 0 of the first hexahedron
    std::vector<NodeIndex> order = bottom;
    std::ranges::sort(order);
    std::optional<FaceRef> first;
    do {
        const auto found = index.find(order);
        REQUIRE(found.has_value());
        if (!first) {
            first = found;
        }
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
        CHECK(*found == *first);
    } while (std::ranges::next_permutation(order).found);

    REQUIRE(first.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    const FaceRef face = *first;
    CHECK(face.element == 0);
    CHECK(index.isOuter(face));
    CHECK(sorted(fem::core::faceNodes(mesh, face)) == sorted(bottom));
}

// REQ-025-09: a face shared by two elements is inner; the outer ones are those
// of the surface.
TEST_CASE("face index tells outer from inner faces", "[core][face_index]")
{
    const Mesh mesh = hexBlock();
    const FaceIndex index(mesh);

    // x = 1 between the first two hexahedra.
    const auto shared = nodesOf(mesh, {1, 4, 13, 10});
    const auto found = index.find(shared);
    REQUIRE(found.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    const FaceRef sharedFace = *found;
    CHECK_FALSE(index.isOuter(sharedFace));
    CHECK((sharedFace.element == 0 || sharedFace.element == 1));
    CHECK(sorted(fem::core::faceNodes(mesh, sharedFace)) == sorted(shared));

    int outer = 0;
    int inner = 0;
    for (const FaceRef& face : allFaces(mesh)) {
        (index.isOuter(face) ? outer : inner) += 1;
    }
    CHECK(outer == 24);     // 2 x 2 on each of the six sides
    CHECK(inner == 2 * 12); // 12 inner faces, each seen from two elements

    CHECK_FALSE(index.isOuter({.element = 0, .face = 6}));
    CHECK_FALSE(index.isOuter({.element = 8, .face = 0}));
    CHECK_FALSE(index.isOuter({.element = -1, .face = 0}));
}

// REQ-025-10: vertices that are not a face are not found.
TEST_CASE("face index does not find a missing face", "[core][face_index]")
{
    const Mesh mesh = hexBlock();
    const FaceIndex index(mesh);
    CHECK_FALSE(index.find(nodesOf(mesh, {0, 1, 4})).has_value());      // part of a face
    CHECK_FALSE(index.find(nodesOf(mesh, {0, 1, 2, 3})).has_value());   // a line
    CHECK_FALSE(index.find(nodesOf(mesh, {0, 1, 13, 12})).has_value()); // a diagonal plane
    CHECK_FALSE(index.find(nodesOf(mesh, {0, 1})).has_value());
    CHECK_FALSE(index.find(std::vector<NodeIndex>{}).has_value());

    const Mesh empty = build({{0, 0, 0}}, {});
    const FaceIndex none(empty);
    CHECK_FALSE(none.find(std::vector<NodeIndex>{0, 0, 0}).has_value());
}

// REQ-025-09: faces shared between a hexahedron, a pyramid, a tetrahedron and
// a wedge.
TEST_CASE("face index of mixed solids", "[core][face_index]")
{
    const Mesh mesh = mixedMesh();
    const FaceIndex index(mesh);

    for (const std::vector<ExternalId>& ids : std::vector<std::vector<ExternalId>>{
             {7, 6, 5, 4}, // hexahedron and pyramid
             {8, 4, 5},    // pyramid and tetrahedron
             {6, 2, 1, 5}, // hexahedron and wedge
         }) {
        const auto shared = nodesOf(mesh, ids);
        const auto found = index.find(shared);
        REQUIRE(found.has_value());
        // NOLINTBEGIN(bugprone-unchecked-optional-access): checked by a REQUIRE.
        CHECK_FALSE(index.isOuter(*found));
        CHECK(sorted(fem::core::faceNodes(mesh, *found)) == sorted(shared));
        // NOLINTEND(bugprone-unchecked-optional-access)
    }

    // Outer faces of each family.
    for (const std::vector<ExternalId>& ids : std::vector<std::vector<ExternalId>>{
             {0, 3, 2, 1}, {8, 6, 7}, {9, 8, 4}, {10, 11, 2, 1}, {11, 6, 2}}) {
        const auto found = index.find(nodesOf(mesh, ids));
        REQUIRE(found.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
        CHECK(index.isOuter(*found));
    }

    int outer = 0;
    int inner = 0;
    for (const FaceRef& face : allFaces(mesh)) {
        (index.isOuter(face) ? outer : inner) += 1;
    }
    CHECK(outer + inner == 6 + 5 + 4 + 5);
    CHECK(inner == 6);
    CHECK(outer == static_cast<int>(fem::core::extractSurface(mesh).faces3d.size()));
}

// REQ-025-09: higher-order elements are found by their vertices.
TEST_CASE("face index of a higher-order element", "[core][face_index]")
{
    std::vector<Vec3> nodes = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (const auto& [a, b] :
         std::vector<std::pair<int, int>>{{0, 1}, {1, 2}, {2, 0}, {3, 0}, {3, 2}, {3, 1}}) {
        nodes.emplace_back(
            0.5 * (nodes[static_cast<std::size_t>(a)] + nodes[static_cast<std::size_t>(b)]));
    }
    const Mesh mesh = build(nodes, {{ElementType::Tet10, {0, 1, 2, 3, 4, 5, 6, 7, 8, 9}}});
    const FaceIndex index(mesh);
    const auto found = index.find(nodesOf(mesh, {3, 2, 1}));
    REQUIRE(found.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    const FaceRef face = *found;
    CHECK(index.isOuter(face));
    CHECK(face.face == 3);
    CHECK(fem::core::faceNodes(mesh, face) == nodesOf(mesh, {1, 2, 3}));
    CHECK_FALSE(index.find(nodesOf(mesh, {4, 5, 6})).has_value()); // mid-side nodes
}

// REQ-025-09: the vertices of a face come in its outward order.
TEST_CASE("face nodes point out of the element", "[core][face_index]")
{
    for (const Mesh& mesh : {hexBlock(), mixedMesh()}) {
        for (const FaceRef& face : allFaces(mesh)) {
            const auto nodes = fem::core::faceNodes(mesh, face);
            REQUIRE((nodes.size() == 3 || nodes.size() == 4));
            const auto vertexCount = static_cast<std::size_t>(
                fem::core::elementTypeInfo(mesh.elementType(face.element)).vertexCount);
            const auto element = mesh.elementNodes(face.element);
            const Vec3 inside = centroid(
                mesh,
                std::vector<NodeIndex>(element.begin(),
                                       element.begin() + static_cast<std::ptrdiff_t>(vertexCount)));
            CHECK(normalOf(mesh, nodes).dot(centroid(mesh, nodes) - inside) > 0.0);
        }
        CHECK(fem::core::faceNodes(mesh, {.element = 0, .face = 9}).empty());
        CHECK(fem::core::faceNodes(mesh, {.element = 99, .face = 0}).empty());
    }
}

// REQ-025-09: the outer faces carry their local face.
TEST_CASE("surface faces carry their local face", "[core][face_index]")
{
    for (const Mesh& mesh : {hexBlock(), mixedMesh()}) {
        const MeshSurface surface = fem::core::extractSurface(mesh);
        const FaceIndex index(mesh);
        REQUIRE_FALSE(surface.faces3d.empty());
        for (const SurfaceFace& face : surface.faces3d) {
            const FaceRef ref{.element = face.element, .face = face.face};
            CHECK(fem::core::faceNodes(mesh, ref) == nodesOf(face));
            CHECK(index.isOuter(ref));
            const auto found = index.find(nodesOf(face));
            REQUIRE(found.has_value());
            // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
            CHECK(*found == ref);
        }
    }
}

// REQ-025-09: the extension by angle stays on a flat side up to 30 degrees and
// turns the corners at 100.
TEST_CASE("grow faces on a block", "[core][face_index]")
{
    const Mesh mesh = hexBlock();
    const MeshSurface surface = fem::core::extractSurface(mesh);
    const FaceIndex index(mesh);
    const auto seed = index.find(nodesOf(mesh, {0, 1, 4, 3}));
    REQUIRE(seed.has_value());

    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    const std::vector<FaceRef> seeds = {*seed, *seed};
    const auto side = fem::core::growFaces(mesh, surface, seeds, 30.0 * kDegree);
    REQUIRE(side.size() == 4);
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(side.front() == *seed);
    for (const FaceRef& face : side) {
        for (const NodeIndex node : fem::core::faceNodes(mesh, face)) {
            CHECK(mesh.nodeCoordinates(node).z() == 0.0);
        }
    }
    CHECK(fem::core::growFaces(mesh, surface, seeds, 30.0 * kDegree) == side); // deterministic

    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    auto all = fem::core::growFaces(mesh, surface, std::vector<FaceRef>{*seed}, 100.0 * kDegree);
    CHECK(all.size() == surface.faces3d.size());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(all.front() == *seed);
    std::ranges::sort(all, {}, [](const FaceRef& f) { return std::pair(f.element, f.face); });
    CHECK(std::ranges::adjacent_find(all) == all.end());

    CHECK(fem::core::growFaces(mesh, surface, std::vector<FaceRef>{}, 100.0 * kDegree).empty());
}

// REQ-025-09: a faceted cylinder grows across its small angles only.
TEST_CASE("grow faces on a faceted cylinder", "[core][face_index]")
{
    constexpr int kSegments = 24; // 15 degrees between faces
    std::vector<Vec3> nodes;
    for (int k = 0; k < 2; ++k) {
        for (int i = 0; i < kSegments; ++i) {
            const double angle = 2.0 * std::numbers::pi * i / kSegments;
            nodes.emplace_back(std::cos(angle), std::sin(angle), k);
            nodes.emplace_back(2.0 * std::cos(angle), 2.0 * std::sin(angle), k);
        }
    }
    const auto inner = [](int i, int k) -> ExternalId {
        return ExternalId{2} * ((i % kSegments) + (kSegments * k));
    };
    const auto outer = [&](int i, int k) -> ExternalId { return inner(i, k) + 1; };
    std::vector<std::pair<ElementType, std::vector<ExternalId>>> elements;
    elements.reserve(kSegments);
    for (int i = 0; i < kSegments; ++i) {
        elements.emplace_back(ElementType::Hex8,
                              std::vector<ExternalId>{inner(i, 0), outer(i, 0), outer(i + 1, 0),
                                                      inner(i + 1, 0), inner(i, 1), outer(i, 1),
                                                      outer(i + 1, 1), inner(i + 1, 1)});
    }
    const Mesh mesh = build(nodes, elements);
    const MeshSurface surface = fem::core::extractSurface(mesh);
    const FaceIndex index(mesh);
    const auto seed =
        index.find(nodesOf(mesh, {outer(0, 0), outer(1, 0), outer(1, 1), outer(0, 1)}));
    REQUIRE(seed.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    REQUIRE(index.isOuter(*seed));

    const auto ring =
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
        fem::core::growFaces(mesh, surface, std::vector<FaceRef>{*seed}, 20.0 * kDegree);
    CHECK(ring.size() == kSegments);
    for (const FaceRef& face : ring) {
        for (const NodeIndex node : fem::core::faceNodes(mesh, face)) {
            CHECK(std::abs(mesh.nodeCoordinates(node).head<2>().norm() - 2.0) < 1e-12);
        }
    }

    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(fem::core::growFaces(mesh, surface, std::vector<FaceRef>{*seed}, 10.0 * kDegree).size() ==
          1);
}
