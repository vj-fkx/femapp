#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using fem::core::ElementHandle;
using fem::core::ElementType;
using fem::core::ExternalId;
using fem::core::Mesh;
using fem::core::MeshBuilder;
using fem::core::NodeIndex;

namespace {

// Value of an optional that the test requires to be present. Written without
// operator* so that static analysis sees the check.
template <typename T>
T required(const std::optional<T>& value)
{
    REQUIRE(value.has_value());
    return value.value_or(T{});
}

ElementHandle add(MeshBuilder& builder, ElementType type, ExternalId id,
                  std::vector<ExternalId> nodes)
{
    const auto handle = builder.addElement(type, id, nodes);
    REQUIRE(handle.has_value());
    return *handle;
}

void addNode(MeshBuilder& builder, ExternalId id, double x, double y, double z)
{
    REQUIRE(builder.addNode(id, Eigen::Vector3d(x, y, z)).has_value());
}

// Mixed mesh: a point, two lines, a triangle and a hexahedron, with
// non-contiguous ids added in any order.
struct MixedMesh
{
    Mesh mesh;
    ElementHandle point;
    ElementHandle line1;
    ElementHandle line2;
    ElementHandle triangle;
    ElementHandle hexahedron;
};

MixedMesh buildMixedMesh()
{
    MeshBuilder builder;
    // Unit cube, ids 101..108, plus two loose nodes.
    addNode(builder, 101, 0, 0, 0);
    addNode(builder, 102, 1, 0, 0);
    addNode(builder, 103, 1, 1, 0);
    addNode(builder, 104, 0, 1, 0);
    addNode(builder, 105, 0, 0, 1);
    addNode(builder, 106, 1, 0, 1);
    addNode(builder, 107, 1, 1, 1);
    addNode(builder, 108, 0, 1, 1);
    addNode(builder, 7, -2, 3, 0.5);
    addNode(builder, 9, 4, -1, 2);

    MixedMesh result;
    result.hexahedron =
        add(builder, ElementType::Hex8, 500, {101, 102, 103, 104, 105, 106, 107, 108});
    result.line1 = add(builder, ElementType::Line2, 20, {7, 101});
    result.triangle = add(builder, ElementType::Tri3, 300, {101, 102, 103});
    result.point = add(builder, ElementType::Point1, 1, {9});
    result.line2 = add(builder, ElementType::Line2, 21, {101, 105});

    REQUIRE(builder.addGroup("volume", 3, {result.hexahedron}).has_value());
    REQUIRE(builder.addGroup("edges", 1, {result.line1, result.line2}).has_value());
    REQUIRE(builder.addGroup("first edge", 1, {result.line1}).has_value());
    REQUIRE(builder.addGroup("edges", 2, {result.triangle}).has_value());

    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    result.mesh = std::move(*mesh);
    return result;
}

std::string errorOf(const fem::core::Expected<void>& result)
{
    REQUIRE_FALSE(result.has_value());
    return result.error().message;
}

template <typename T>
std::string errorOf(const fem::core::Expected<T>& result)
{
    REQUIRE_FALSE(result.has_value());
    return result.error().message;
}

} // namespace

// REQ-003-04, REQ-003-05, REQ-003-06
TEST_CASE("a mixed mesh answers queries on nodes and elements", "[core][mesh]")
{
    const MixedMesh mixed = buildMixedMesh();
    const Mesh& mesh = mixed.mesh;

    CHECK(mesh.nodeCount() == 10);
    CHECK(mesh.elementCount() == 5);
    CHECK(mesh.elementCount(ElementType::Line2) == 2);
    CHECK(mesh.elementCount(ElementType::Hex8) == 1);
    CHECK(mesh.elementCount(ElementType::Tet4) == 0);
    CHECK(mesh.dimension() == 3);

    // Node ids and indices.
    const NodeIndex node107 = required(mesh.findNode(107));
    CHECK(mesh.nodeId(node107) == 107);
    CHECK(mesh.nodeCoordinates(node107) == Eigen::Vector3d(1, 1, 1));
    CHECK(mesh.nodeCoordinates(required(mesh.findNode(7))) == Eigen::Vector3d(-2, 3, 0.5));
    CHECK_FALSE(mesh.findNode(8).has_value());

    // Blocks follow the ElementType order: Point1, Line2, Tri3, Hex8.
    const auto blocks = mesh.blocks();
    REQUIRE(blocks.size() == 4);
    CHECK(blocks[0].type == ElementType::Point1);
    CHECK(blocks[1].type == ElementType::Line2);
    CHECK(blocks[2].type == ElementType::Tri3);
    CHECK(blocks[3].type == ElementType::Hex8);
    CHECK(blocks[1].firstElement == 1);
    CHECK(blocks[3].firstElement == 4);

    // Element ids, types and nodes.
    for (const ExternalId id : {1, 20, 21, 300, 500}) {
        CHECK(mesh.elementId(required(mesh.findElement(id))) == id);
    }
    CHECK_FALSE(mesh.findElement(2).has_value());

    const auto hex = required(mesh.findElement(500));
    CHECK(mesh.elementType(hex) == ElementType::Hex8);
    const auto hexNodes = mesh.elementNodes(hex);
    REQUIRE(hexNodes.size() == 8);
    CHECK(mesh.nodeId(hexNodes[0]) == 101);
    CHECK(mesh.nodeId(hexNodes[6]) == 107);

    const auto line = required(mesh.findElement(21));
    CHECK(mesh.elementType(line) == ElementType::Line2);
    REQUIRE(mesh.elementNodes(line).size() == 2);
    CHECK(mesh.nodeId(mesh.elementNodes(line)[1]) == 105);
}

// REQ-003-07
TEST_CASE("bounding box of a mesh", "[core][mesh]")
{
    const MixedMesh mixed = buildMixedMesh();
    const fem::core::BoundingBox box = mixed.mesh.boundingBox();
    CHECK_FALSE(box.isEmpty());
    CHECK(box.min == Eigen::Vector3d(-2, -1, 0));
    CHECK(box.max == Eigen::Vector3d(4, 3, 2));

    MeshBuilder empty;
    const auto emptyMesh = empty.build();
    REQUIRE(emptyMesh.has_value());
    CHECK(emptyMesh->boundingBox().isEmpty());
    CHECK(emptyMesh->nodeCount() == 0);
    CHECK(emptyMesh->elementCount() == 0);
    CHECK(emptyMesh->dimension() == 0);
}

// REQ-003-11, REQ-003-12, REQ-003-13
TEST_CASE("groups are found by name and give their nodes", "[core][mesh][group]")
{
    const MixedMesh mixed = buildMixedMesh();
    const Mesh& mesh = mixed.mesh;
    REQUIRE(mesh.groups().size() == 4);

    const fem::core::Group* volume = mesh.findGroup("volume", 3);
    REQUIRE(volume != nullptr);
    CHECK(volume->dimension == 3);
    REQUIRE(volume->elements.size() == 1);
    CHECK(mesh.elementId(volume->elements[0]) == 500);
    CHECK(mesh.groupNodes(*volume).size() == 8);

    // An element in two groups; the point and the triangle in no 1D group.
    const fem::core::Group* edges = mesh.findGroup("edges", 1);
    const fem::core::Group* firstEdge = mesh.findGroup("first edge", 1);
    REQUIRE(edges != nullptr);
    REQUIRE(firstEdge != nullptr);
    CHECK(edges->elements.size() == 2);
    CHECK(firstEdge->elements.size() == 1);
    CHECK(firstEdge->elements[0] == edges->elements[0]);

    // Nodes of the 1D group: 7, 101 and 105, sorted and unique.
    const std::vector<NodeIndex> nodes = mesh.groupNodes(*edges);
    REQUIRE(nodes.size() == 3);
    CHECK(std::ranges::is_sorted(nodes));

    // The same name in two dimensions.
    CHECK(mesh.findGroups("edges").size() == 2);
    CHECK(mesh.findGroup("edges", 2) != nullptr);
    CHECK(mesh.findGroup("edges", 3) == nullptr);
    CHECK(mesh.findGroups("missing").empty());
}

// REQ-010-25 (design 010 §5.7): with many groups, each found by name and
// dimension through the index; findGroups in the order the groups were
// added; groups() unchanged.
TEST_CASE("many groups are found by their index", "[core][mesh][group]")
{
    MeshBuilder builder;
    REQUIRE(builder.addNode(1, Eigen::Vector3d(0, 0, 0)).has_value());
    REQUIRE(builder.addNode(2, Eigen::Vector3d(1, 0, 0)).has_value());
    constexpr int kGroups = 3000;
    std::vector<ElementHandle> lines;
    lines.reserve(kGroups);
    std::vector<ElementHandle> points;
    points.reserve(kGroups);
    for (int i = 0; i < kGroups; ++i) {
        const std::array<ExternalId, 2> nodes{1, 2};
        const auto line = builder.addElement(ElementType::Line2, i + 1, nodes);
        REQUIRE(line.has_value());
        lines.push_back(*line);
    }
    const std::array<ExternalId, 1> node{1};
    for (int i = 0; i < kGroups; ++i) {
        const auto point = builder.addElement(ElementType::Point1, kGroups + i + 1, node);
        REQUIRE(point.has_value());
        points.push_back(*point);
    }
    // Names added out of order; every third name also as a group of points
    // (dimension 0), added after the lines.
    std::vector<std::string> names;
    names.reserve(kGroups);
    for (int i = 0; i < kGroups; ++i) {
        names.push_back("g" + std::to_string((i * 7919) % kGroups));
    }
    for (int i = 0; i < kGroups; ++i) {
        REQUIRE(builder
                    .addGroup(names[static_cast<std::size_t>(i)], 1,
                              {lines[static_cast<std::size_t>(i)]})
                    .has_value());
    }
    for (int i = 0; i < kGroups; i += 3) {
        REQUIRE(builder
                    .addGroup(names[static_cast<std::size_t>(i)], 0,
                              {points[static_cast<std::size_t>(i)]})
                    .has_value());
    }
    const auto built = builder.build();
    REQUIRE(built.has_value());
    const Mesh& mesh = *built;
    REQUIRE(mesh.groups().size() == static_cast<std::size_t>(kGroups + kGroups / 3));
    // groups() keeps the order added.
    CHECK(mesh.groups()[0].name == names[0]);
    CHECK(mesh.groups()[0].dimension == 1);
    CHECK(mesh.groups()[kGroups].name == names[0]);
    CHECK(mesh.groups()[kGroups].dimension == 0);
    for (int i = 0; i < kGroups; ++i) {
        const std::string& name = names[static_cast<std::size_t>(i)];
        const fem::core::Group* line = mesh.findGroup(name, 1);
        REQUIRE(line != nullptr);
        CHECK(line == &mesh.groups()[static_cast<std::size_t>(i)]);
        CHECK(mesh.elementId(line->elements.front()) == i + 1);
        const fem::core::Group* point = mesh.findGroup(name, 0);
        const auto both = mesh.findGroups(name);
        if (i % 3 == 0) {
            REQUIRE(point != nullptr);
            CHECK(point->dimension == 0);
            // In the order added: the line group, then the point group.
            REQUIRE(both.size() == 2);
            CHECK(both[0] == line);
            CHECK(both[1] == point);
        } else {
            CHECK(point == nullptr);
            CHECK(both.size() == 1);
        }
        CHECK(mesh.findGroup(name, 2) == nullptr);
    }
    CHECK(mesh.findGroup("g", 1) == nullptr);
    CHECK(mesh.findGroups("zzz").empty());
    // A mesh without groups.
    const Mesh empty;
    CHECK(empty.findGroup("g0", 1) == nullptr);
    CHECK(empty.findGroups("g0").empty());
}

// REQ-003-09
TEST_CASE("invalid elements are refused with a message naming them", "[core][mesh][error]")
{
    MeshBuilder builder;
    for (ExternalId id = 1; id <= 4; ++id) {
        addNode(builder, id, static_cast<double>(id), 0, 0);
    }

    const std::vector<ExternalId> tooFew = {1, 2, 3};
    const std::string wrongCount = errorOf(builder.addElement(ElementType::Tet4, 12, tooFew));
    CHECK_THAT(wrongCount, ContainsSubstring("Element 12 (Tet4)") && ContainsSubstring("3 nodes") &&
                               ContainsSubstring("needs 4"));

    const std::vector<ExternalId> missing = {1, 2, 999};
    const std::string missingNode = errorOf(builder.addElement(ElementType::Tri3, 13, missing));
    CHECK_THAT(missingNode, ContainsSubstring("Element 13") && ContainsSubstring("node 999"));

    const std::vector<ExternalId> repeated = {1, 2, 2};
    const std::string repeatedNode = errorOf(builder.addElement(ElementType::Tri3, 14, repeated));
    CHECK_THAT(repeatedNode, ContainsSubstring("Element 14") && ContainsSubstring("node 2") &&
                                 ContainsSubstring("more than once"));

    // The refused elements left nothing behind.
    const std::vector<ExternalId> good = {1, 2, 3};
    REQUIRE(builder.addElement(ElementType::Tri3, 15, good).has_value());
    const auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    CHECK(mesh->elementCount() == 1);
    CHECK(mesh->elementNodes(0).size() == 3);
}

// REQ-003-10
TEST_CASE("repeated node and element ids are refused", "[core][mesh][error]")
{
    SECTION("nodes")
    {
        MeshBuilder builder;
        addNode(builder, 5, 0, 0, 0);
        addNode(builder, 6, 1, 0, 0);
        addNode(builder, 5, 2, 0, 0);
        CHECK_THAT(errorOf(builder.finishNodes()), ContainsSubstring("Node id 5"));
    }
    SECTION("elements")
    {
        MeshBuilder builder;
        addNode(builder, 1, 0, 0, 0);
        addNode(builder, 2, 1, 0, 0);
        add(builder, ElementType::Line2, 8, {1, 2});
        add(builder, ElementType::Point1, 8, {1});
        CHECK_THAT(errorOf(builder.build()), ContainsSubstring("Element id 8"));
    }
    SECTION("nodes after elements")
    {
        MeshBuilder builder;
        addNode(builder, 1, 0, 0, 0);
        add(builder, ElementType::Point1, 1, {1});
        CHECK_THAT(errorOf(builder.addNode(2, Eigen::Vector3d::Zero())),
                   ContainsSubstring("Node 2"));
    }
}

// REQ-003-14
TEST_CASE("invalid groups are refused with a message naming them", "[core][mesh][error]")
{
    MeshBuilder builder;
    addNode(builder, 1, 0, 0, 0);
    addNode(builder, 2, 1, 0, 0);
    addNode(builder, 3, 0, 1, 0);
    const ElementHandle line = add(builder, ElementType::Line2, 40, {1, 2});
    const ElementHandle triangle = add(builder, ElementType::Tri3, 41, {1, 2, 3});

    REQUIRE(builder.addGroup("wall", 2, {triangle}).has_value());
    CHECK_THAT(errorOf(builder.addGroup("wall", 2, {triangle})),
               ContainsSubstring("2D group named 'wall'"));
    CHECK_THAT(errorOf(builder.addGroup("mixed", 2, {triangle, line})),
               ContainsSubstring("'mixed'") && ContainsSubstring("element 40") &&
                   ContainsSubstring("1D"));
    // Same name in another dimension is fine.
    CHECK(builder.addGroup("wall", 1, {line}).has_value());
}

// NFR-003-01: memory close to the raw data (coordinates in double,
// connectivity in 32-bit integers).
TEST_CASE("mesh memory stays within 1.5 times the raw data", "[core][mesh][memory]")
{
    constexpr int kCells = 32; // 32^3 cubes, 6 tetrahedra each: 196 608 Tet4
    constexpr int kSide = kCells + 1;
    MeshBuilder builder;
    builder.reserveNodes(static_cast<std::size_t>(kSide) * kSide * kSide);
    ExternalId nodeId = 1;
    for (int k = 0; k < kSide; ++k) {
        for (int j = 0; j < kSide; ++j) {
            for (int i = 0; i < kSide; ++i) {
                REQUIRE(builder.addNode(nodeId++, Eigen::Vector3d(i, j, k)).has_value());
            }
        }
    }
    const auto at = [](int i, int j, int k) -> ExternalId {
        return 1 + i + kSide * (j + kSide * k);
    };

    std::vector<ElementHandle> all;
    ExternalId elementId = 1;
    for (int k = 0; k < kCells; ++k) {
        for (int j = 0; j < kCells; ++j) {
            for (int i = 0; i < kCells; ++i) {
                const std::array<ExternalId, 8> c = {at(i, j, k),
                                                     at(i + 1, j, k),
                                                     at(i + 1, j + 1, k),
                                                     at(i, j + 1, k),
                                                     at(i, j, k + 1),
                                                     at(i + 1, j, k + 1),
                                                     at(i + 1, j + 1, k + 1),
                                                     at(i, j + 1, k + 1)};
                // Six tetrahedra around the diagonal 0-6.
                const std::array<std::array<int, 4>, 6> tets = {{{0, 1, 2, 6},
                                                                 {0, 2, 3, 6},
                                                                 {0, 3, 7, 6},
                                                                 {0, 7, 4, 6},
                                                                 {0, 4, 5, 6},
                                                                 {0, 5, 1, 6}}};
                for (const auto& t : tets) {
                    const std::array<ExternalId, 4> nodes = {
                        c.at(static_cast<std::size_t>(t[0])), c.at(static_cast<std::size_t>(t[1])),
                        c.at(static_cast<std::size_t>(t[2])), c.at(static_cast<std::size_t>(t[3]))};
                    const auto handle = builder.addElement(ElementType::Tet4, elementId++, nodes);
                    REQUIRE(handle.has_value());
                    all.push_back(*handle);
                }
            }
        }
    }
    const auto added = builder.addGroup("domain", 3, std::move(all));
    REQUIRE(added.has_value());
    const auto mesh = builder.build();
    REQUIRE(mesh.has_value());

    const auto elements = static_cast<double>(mesh->elementCount());
    const auto nodes = static_cast<double>(mesh->nodeCount());
    const double raw = elements * 4 * sizeof(std::int32_t) + nodes * 3 * sizeof(double);
    const double ratio = static_cast<double>(mesh->memoryUsage()) / raw;
    INFO("memory / raw data = " << ratio);
    CHECK(mesh->elementCount() == 6 * kCells * kCells * kCells);
    CHECK(ratio <= 1.5);
}

// Feature 028 (NFR-028-04): the bulk path gives the same mesh as one by one.
TEST_CASE("NFR-028-04: nodes and elements added in bulk make the same mesh", "[core][mesh][bulk]")
{
    const MixedMesh source = buildMixedMesh();
    const Mesh& from = source.mesh;

    // One by one: the nodes of the mixed mesh, two more, and the elements by id.
    MeshBuilder single;
    for (NodeIndex n = 0; n < from.nodeCount(); ++n) {
        REQUIRE(single.addNode(from.nodeId(n), from.nodeCoordinates(n)).has_value());
    }
    REQUIRE(single.addNode(200, Eigen::Vector3d(5, 6, 7)).has_value());
    REQUIRE(single.addNode(201, Eigen::Vector3d(8, 9, 1)).has_value());
    for (const fem::core::ElementBlock& block : from.blocks()) {
        for (int e = 0; e < block.elementCount(); ++e) {
            const fem::core::ElementIndex index = block.firstElement + e;
            std::vector<ExternalId> ids;
            for (const NodeIndex n : from.elementNodes(index)) {
                ids.push_back(from.nodeId(n));
            }
            add(single, block.type, from.elementId(index), ids);
        }
    }
    const fem::core::ElementHandle wedge =
        add(single, ElementType::Wedge6, 900, {101, 102, 103, 105, 106, 107});
    REQUIRE(single.addGroup("wedge", 3, {wedge}).has_value());
    const auto expected = single.build();
    REQUIRE(expected.has_value());

    // In bulk.
    MeshBuilder bulk;
    bulk.reserveNodes(static_cast<std::size_t>(from.nodeCount()) + 2);
    const auto old = bulk.addNodesOf(from);
    REQUIRE(old.has_value());
    CHECK(*old == 0);
    const std::array<double, 2> x = {5, 8};
    const std::array<double, 2> y = {6, 9};
    const std::array<double, 2> z = {7, 1};
    const auto added = bulk.addNodes(200, x, y, z);
    REQUIRE(added.has_value());
    CHECK(*added == from.nodeCount());
    for (const fem::core::ElementBlock& block : from.blocks()) {
        std::vector<ExternalId> ids;
        ids.reserve(static_cast<std::size_t>(block.elementCount()));
        for (int e = 0; e < block.elementCount(); ++e) {
            ids.push_back(from.elementId(block.firstElement + e));
        }
        const auto first = bulk.addElements(block.type, ids, block.connectivity);
        REQUIRE(first.has_value());
        CHECK(first->type == block.type);
        CHECK(first->local == 0);
    }
    const std::array<ExternalId, 1> wedgeId = {900};
    const auto bulkWedge = bulk.addElements(ElementType::Wedge6, wedgeId, {0, 1, 2, 4, 5, 6});
    REQUIRE(bulkWedge.has_value());
    REQUIRE(bulk.addGroup("wedge", 3, {*bulkWedge}).has_value());
    const auto built = bulk.build();
    REQUIRE(built.has_value());

    REQUIRE(built->nodeCount() == expected->nodeCount());
    for (NodeIndex n = 0; n < expected->nodeCount(); ++n) {
        CHECK(built->nodeId(n) == expected->nodeId(n));
        CHECK(built->nodeCoordinates(n) == expected->nodeCoordinates(n));
    }
    REQUIRE(built->elementCount() == expected->elementCount());
    for (fem::core::ElementIndex e = 0; e < expected->elementCount(); ++e) {
        CHECK(built->elementType(e) == expected->elementType(e));
        CHECK(built->elementId(e) == expected->elementId(e));
        CHECK(std::ranges::equal(built->elementNodes(e), expected->elementNodes(e)));
    }
    REQUIRE(built->findGroup("wedge", 3) != nullptr);
    CHECK(built->findGroup("wedge", 3)->elements == expected->findGroup("wedge", 3)->elements);
    CHECK(built->findNode(201) == expected->findNode(201));
    CHECK(built->liesInXYPlane() == expected->liesInXYPlane());
}

TEST_CASE("NFR-028-04: elements added in bulk are checked as one by one",
          "[core][mesh][bulk][error]")
{
    MeshBuilder builder;
    const std::array<double, 4> x = {0, 1, 0, 1};
    const std::array<double, 4> y = {0, 0, 1, 1};
    const std::array<double, 4> z = {0, 0, 0, 0};
    REQUIRE(builder.addNodes(11, x, y, z).has_value());
    const std::array<double, 1> one = {0};
    CHECK_THAT(errorOf(builder.addNodes(20, one, y, z)), ContainsSubstring("differ"));

    const std::array<ExternalId, 3> ids = {1, 2, 3};
    CHECK_THAT(errorOf(builder.addElements(ElementType::Tri3, ids, {0, 1, 2})),
               ContainsSubstring("need 9 nodes"));
    CHECK_THAT(errorOf(builder.addElements(ElementType::Tri3, ids, {0, 1, 2, 1, 3, 2, 0, 4, 1})),
               ContainsSubstring("Element 3 (Tri3)") && ContainsSubstring("node index 4"));
    CHECK_THAT(errorOf(builder.addElements(ElementType::Tri3, ids, {0, 1, 2, 1, 3, 3, 0, 0, 1})),
               ContainsSubstring("Element 2 (Tri3)") && ContainsSubstring("node 14") &&
                   ContainsSubstring("more than once"));
    // Many elements in parallel: the first bad one is named.
    std::vector<ExternalId> many(50'000);
    std::vector<NodeIndex> nodes;
    for (std::size_t e = 0; e < many.size(); ++e) {
        many[e] = static_cast<ExternalId>(100 + e);
        nodes.insert(nodes.end(), {0, 1, 2});
    }
    nodes[(30'000 * 3) + 2] = 1;
    nodes[(40'000 * 3) + 2] = -1;
    CHECK_THAT(errorOf(builder.addElements(ElementType::Tri3, many, nodes)),
               ContainsSubstring("Element 30100 (Tri3)"));
    CHECK_THAT(errorOf(builder.addNodesOf(Mesh{})), ContainsSubstring("nodes must come first"));

    // The refused ones left nothing behind.
    const auto good = builder.addElements(ElementType::Tri3, ids, {0, 1, 2, 1, 3, 2, 0, 3, 2});
    REQUIRE(good.has_value());
    CHECK(good->local == 0);
    const auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    CHECK(mesh->elementCount() == 3);
    CHECK(mesh->elementId(2) == 3);
}
