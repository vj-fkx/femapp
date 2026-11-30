// Feature 014 (T06): the meshes of the project file and the line mesh map
// (REQ-014-02, 03, 07; design §5.2).

#include "json_codec.hpp"
#include "project_results.hpp"
#include "tree_text.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/io/gmsh_reader.hpp>
#include <fem/mesher/line_mesher.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <bit>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <set>
#include <string>
#include <vector>

using fem::io::detail::CodecError;
using fem::io::detail::Json;
using fem::io::detail::JsonReader;
using fem::io::detail::MeshTable;
using fem::io::detail::readMesh;
using fem::io::detail::writeBlob;
using fem::io::detail::writeMesh;
namespace core = fem::core;
namespace geom = fem::geom;
namespace mesher = fem::mesher;

namespace {

const std::filesystem::path kDataDir = std::filesystem::path(FEMAPP_TEST_DATA_DIR) / "gmsh";

bool sameBits(double a, double b)
{
    return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

using fem::io::test::throughText;

core::Mesh loadMesh(const std::string& name)
{
    auto read = fem::io::readGmsh(kDataDir / name);
    REQUIRE(read.has_value());
    return std::move(read->mesh);
}

// The same mesh, index for index.
void checkSameMesh(const core::Mesh& after, const core::Mesh& before)
{
    REQUIRE(after.nodeCount() == before.nodeCount());
    REQUIRE(after.elementCount() == before.elementCount());
    for (core::NodeIndex n = 0; n < before.nodeCount(); ++n) {
        CHECK(after.nodeId(n) == before.nodeId(n));
        const Eigen::Vector3d a = after.nodeCoordinates(n);
        const Eigen::Vector3d b = before.nodeCoordinates(n);
        CHECK((sameBits(a.x(), b.x()) && sameBits(a.y(), b.y()) && sameBits(a.z(), b.z())));
    }
    for (core::ElementIndex e = 0; e < before.elementCount(); ++e) {
        CHECK(after.elementType(e) == before.elementType(e));
        CHECK(after.elementId(e) == before.elementId(e));
        const auto a = after.elementNodes(e);
        const auto b = before.elementNodes(e);
        CHECK(std::vector<core::NodeIndex>(a.begin(), a.end()) ==
              std::vector<core::NodeIndex>(b.begin(), b.end()));
    }
    REQUIRE(after.groups().size() == before.groups().size());
    for (std::size_t g = 0; g < before.groups().size(); ++g) {
        CHECK(after.groups()[g].name == before.groups()[g].name);
        CHECK(after.groups()[g].dimension == before.groups()[g].dimension);
        CHECK(after.groups()[g].elements == before.groups()[g].elements);
    }
}

void checkSameMap(const mesher::LineMeshMap& after, const mesher::LineMeshMap& before)
{
    REQUIRE(after.elements.size() == before.elements.size());
    for (std::size_t i = 0; i < before.elements.size(); ++i) {
        CHECK(after.elements[i].entity == before.elements[i].entity);
        CHECK(after.elements[i].segment == before.elements[i].segment);
    }
    REQUIRE(after.nodes.size() == before.nodes.size());
    for (std::size_t i = 0; i < before.nodes.size(); ++i) {
        CHECK(after.nodes[i].entities == before.nodes[i].entities);
        CHECK(after.nodes[i].vertex == before.nodes[i].vertex);
    }
}

CodecError readError(const Json& mesh)
{
    const auto read = readMesh(JsonReader(mesh));
    REQUIRE_FALSE(read.has_value());
    return read.error();
}

} // namespace

TEST_CASE("a mesh of every type goes to JSON and back", "[io][project]")
{
    const std::string name =
        GENERATE(as<std::string>{}, "all_types.msh", "segment_o2.msh", "square_tri6.msh",
                 "square_quad9.msh", "box_tet10.msh", "box_hex20.msh", "box_wedge15.msh");
    INFO(name);
    const core::Mesh mesh = loadMesh(name);
    const Json written = throughText(writeMesh(mesh, nullptr));
    CHECK_FALSE(written.contains("map"));

    const auto read = readMesh(JsonReader(written));
    REQUIRE(read.has_value());
    CHECK(read->map == nullptr);
    checkSameMesh(*read->mesh, mesh);
    CHECK(throughText(writeMesh(*read->mesh, nullptr)).dump() == written.dump());

    // The tree with its binary blobs, as the binary format keeps it.
    const Json tree = writeMesh(mesh, nullptr);
    const auto fromTree = readMesh(JsonReader(tree));
    REQUIRE(fromTree.has_value());
    CHECK(writeMesh(*fromTree->mesh, nullptr) == tree);
}

TEST_CASE("the test meshes cover the element types of the task", "[io][project]")
{
    std::set<std::string> types;
    for (const char* name :
         {"all_types.msh", "segment_o2.msh", "square_tri6.msh", "square_quad9.msh", "box_tet10.msh",
          "box_hex20.msh", "box_wedge15.msh"}) {
        const core::Mesh mesh = loadMesh(name);
        for (const core::ElementBlock& block : mesh.blocks()) {
            types.insert(std::string(core::elementTypeInfo(block.type).name));
        }
    }
    for (const char* type : {"Line2", "Line3", "Tri3", "Tri6", "Quad4", "Quad8", "Quad9", "Tet4",
                             "Tet10", "Hex8", "Hex20", "Hex27", "Wedge6", "Wedge15", "Pyramid5"}) {
        INFO(type);
        CHECK(types.contains(type));
    }
}

TEST_CASE("a line mesh keeps its map", "[io][project]")
{
    // A T joint and a crossing: nodes on several entities, and a point.
    geom::Drawing drawing;
    drawing.restore({{.id = geom::EntityId{1},
                      .shape = geom::LineEntity{.start = Eigen::Vector3d(0, 0, 0),
                                                .end = Eigen::Vector3d(4, 0, 0)}},
                     {.id = geom::EntityId{2},
                      .shape = geom::LineEntity{.start = Eigen::Vector3d(2, 0, 0),
                                                .end = Eigen::Vector3d(2, 3, 0)}},
                     {.id = geom::EntityId{3},
                      .shape = geom::PolylineEntity{.vertices = {Eigen::Vector3d(1, 1, 0),
                                                                 Eigen::Vector3d(3, 1, 0),
                                                                 Eigen::Vector3d(3, 2, 0)},
                                                    .closed = false}},
                     {.id = geom::EntityId{4},
                      .shape = geom::PointEntity{.position = Eigen::Vector3d(5, 5, 0)}}},
                    4);
    mesher::LineMeshOptions options;
    options.defaults.divisions = 2;
    auto result = mesher::meshLines(drawing, options);
    REQUIRE(result.has_value());
    REQUIRE_FALSE(result->report.splits.empty());

    const Json written = throughText(writeMesh(result->mesh, &result->map));
    const auto read = readMesh(JsonReader(written));
    REQUIRE(read.has_value());
    checkSameMesh(*read->mesh, result->mesh);
    REQUIRE(read->map != nullptr);
    checkSameMap(*read->map, result->map);
    CHECK(throughText(writeMesh(*read->mesh, read->map.get())).dump() == written.dump());
}

TEST_CASE("meshes are kept once by pointer", "[io][project]")
{
    const auto first = std::make_shared<const core::Mesh>(loadMesh("segment_o2.msh"));
    const auto second = std::make_shared<const core::Mesh>(loadMesh("square_tri6.msh"));
    const auto map = std::make_shared<const mesher::LineMeshMap>();
    MeshTable table;
    CHECK(table.add(first, map) == 0);
    CHECK(table.add(second, nullptr) == 1);
    CHECK(table.add(first, nullptr) == 0);
    CHECK(table.find(second.get()) == 1);
    CHECK_FALSE(table.find(nullptr).has_value());
    REQUIRE(table.meshes().size() == 2);
    CHECK(table.meshes()[0].map == map);
}

TEST_CASE("a bad mesh names the place of the fault", "[io][project]")
{
    const Json good = writeMesh(loadMesh("square_tri6.msh"), nullptr);
    const std::size_t nodeCount = good.at("nodes").at("ids").get_binary().size() / 8;

    SECTION("a node index outside the mesh")
    {
        Json bad = good;
        auto nodes =
            JsonReader(bad).at("blocks")->at(std::size_t{0})->at("nodes")->blob<std::int32_t>();
        REQUIRE(nodes.has_value());
        (*nodes)[1] = static_cast<std::int32_t>(nodeCount);
        bad["blocks"][0]["nodes"] = writeBlob<std::int32_t>(*nodes);
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::Inconsistent);
        CHECK(error.where == "/blocks/0/nodes");
    }
    SECTION("a repeated node id")
    {
        Json bad = good;
        auto ids = JsonReader(bad).at("nodes")->at("ids")->blob<std::int64_t>();
        REQUIRE(ids.has_value());
        (*ids)[2] = (*ids)[0];
        bad["nodes"]["ids"] = writeBlob<std::int64_t>(*ids);
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::Inconsistent);
        CHECK(error.where == "/nodes/ids");
    }
    SECTION("a repeated element id")
    {
        Json bad = good;
        const std::size_t last = bad["blocks"].size() - 1;
        auto ids = JsonReader(bad).at("blocks")->at(last)->at("ids")->blob<std::int64_t>();
        REQUIRE(ids.has_value());
        REQUIRE(ids->size() >= 2);
        (*ids)[1] = (*ids)[0];
        bad["blocks"][last]["ids"] = writeBlob<std::int64_t>(*ids);
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::Inconsistent);
    }
    SECTION("a connectivity of the wrong size")
    {
        Json bad = good;
        bad["blocks"][0]["type"] = "Line2";
        bad["blocks"][0]["nodes"] = writeBlob<std::int32_t>(std::vector<std::int32_t>{0});
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::InvalidBlob);
        CHECK(error.where == "/blocks/0/nodes");
    }
    SECTION("an unknown element type")
    {
        Json bad = good;
        bad["blocks"][0]["type"] = "Tri4";
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::WrongType);
        CHECK(error.where == "/blocks/0/type");
    }
    SECTION("a group with an element outside the mesh")
    {
        Json bad = good;
        REQUIRE_FALSE(bad["groups"].empty());
        bad["groups"][0]["elements"] = writeBlob<std::int32_t>(std::vector<std::int32_t>{-1});
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::Inconsistent);
        CHECK(error.where == "/groups/0/elements");
    }
    SECTION("a map of another size")
    {
        Json bad = good;
        bad["map"] = {{"elements",
                       {{"entity", writeBlob<std::uint64_t>(std::vector<std::uint64_t>{1})},
                        {"segment", writeBlob<std::int32_t>(std::vector<std::int32_t>{0})}}},
                      {"nodes", Json::object()}};
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::InvalidBlob);
        CHECK(error.where == "/map/elements/entity");
    }
}
