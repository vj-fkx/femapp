// Feature 027, T15 (REQ-027-29; design §5.11): version 11 of the project
// file, in both formats: the surfaces (their open shell, layer, color and
// mesh options) and the mesh type of the solids; a version 10 file opens
// with the defaults; a newer one is refused.

#include "binary_format.hpp"
#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/solid_record.hpp>
#include <fem/geom/surface.hpp>
#include <fem/io/project.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/mesher/sweep_mesher.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>
#include <tl/expected.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace core = fem::core;
namespace detail = fem::io::detail;
namespace mesher = fem::mesher;
namespace geom = fem::geom;
using fem::io::Project;
using fem::io::ProjectError;
using fem::io::ProjectFormat;
using geom::EntityId;
using geom::Vec3;
using Json = nlohmann::json;

constexpr double kTol = 1e-9;

template <typename T, typename E>
const T& value(const tl::expected<T, E>& expected)
{
    REQUIRE(expected.has_value());
    if (!expected.has_value()) {
        throw std::logic_error("no value");
    }
    return *expected;
}

geom::SolidEntity box(const Vec3& corner)
{
    return value(geom::makeBox(geom::WorkPlane{}, corner, Vec3(2, 1, 1), kTol));
}

// The first `faces` faces of a box, as a surface: the record of the box made
// into one open shell (FORWARD, open), as a surface's record is.
geom::SurfaceEntity facesOfBox(const Vec3& corner, std::int32_t faces)
{
    const geom::SolidRecord record = value(geom::solidRecord(box(corner)));
    const std::vector<std::int32_t>& shells = record.shells;
    // The orientation of the solid, then the shell: orientation, closed, the
    // face count and the (face, orientation) pairs.
    REQUIRE(shells.size() == 4 + (2 * static_cast<std::size_t>(shells[3])));
    REQUIRE(faces < shells[3]);
    geom::SolidRecord open = record;
    open.shells = {shells[1], 0, 0, faces};
    open.shells.insert(open.shells.end(), shells.begin() + 4,
                       shells.begin() + 4 + (2 * static_cast<std::ptrdiff_t>(faces)));
    return value(geom::surfaceFromRecord(open));
}

std::vector<mesher::SurfaceFaceOrigin> surfaceFaces()
{
    return {{.entity = EntityId{1}, .face = 0, .elements = {0, 1}},
            {.entity = EntityId{4}, .face = 2, .elements = {}},
            {.entity = EntityId{1ULL << 40U}, .face = 7, .elements = {1}}};
}

geom::SurfaceMeshOptions surfaceOptions()
{
    return {.size = 0.25,
            .element = geom::RegionElement::Quad,
            .method = geom::RegionMethod::Structured};
}

// Entities 1 to 3: a surface of one face, one of five faces, one with mesh
// options (on a layer, with a color); 4: a solid meshed as a surface; 5: a
// solid with the default options.
Project surfaceProject()
{
    Project project;
    geom::Drawing& drawing = project.drawing;
    const geom::DrawingEdit layer =
        value(geom::addLayer(drawing, "Shells", geom::Color{.r = 0, .g = 128, .b = 255}));
    drawing.apply(layer);
    const geom::LayerId shells = layer.layersAdded.front().id;
    const auto add = [&](geom::EntityShape shape, geom::LayerId on = {},
                         std::optional<geom::Color> color = std::nullopt) {
        drawing.apply({.removed = {},
                       .added = {{.id = drawing.nextId(),
                                  .shape = std::move(shape),
                                  .layer = on,
                                  .color = color}}});
    };
    add(facesOfBox(Vec3(0, 0, 0), 1));
    add(facesOfBox(Vec3(5, 0, 0), 5));
    geom::SurfaceEntity optioned = facesOfBox(Vec3(10, 0, 0), 3);
    optioned.mesh = surfaceOptions();
    add(optioned, shells, geom::Color{.r = 1, .g = 2, .b = 3});
    geom::SolidEntity asSurface = box(Vec3(15, 0, 0));
    asSurface.mesh.kind = geom::SolidMeshKind::Surface;
    add(asSurface);
    add(box(Vec3(20, 0, 0)));

    // REQ-027-30: a mesh of the first surface (a Quad4 and a Tri3), with the
    // faces of the surfaces in its map, and the solid meshed as a surface
    // left out of the sweeps.
    core::MeshBuilder builder;
    const std::array<Vec3, 5> points{Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0),
                                     Vec3(-1, 0, 0)};
    for (std::size_t i = 0; i < points.size(); ++i) {
        (void)value(builder.addNode(static_cast<core::ExternalId>(i + 1), points.at(i)));
    }
    const std::array<core::ExternalId, 4> quad{1, 2, 3, 4};
    const std::array<core::ExternalId, 3> tri{1, 4, 5};
    (void)value(builder.addElement(core::ElementType::Quad4, 1, quad));
    (void)value(builder.addElement(core::ElementType::Tri3, 2, tri));
    auto mesh = std::make_shared<const core::Mesh>(value(builder.build()));
    auto map = std::make_shared<mesher::LineMeshMap>();
    map->elements.assign(2, {.entity = EntityId{1}, .segment = 0});
    map->nodes.resize(points.size());
    map->surfaceFaces = surfaceFaces();
    map->solidsLeftOut = {{EntityId{4}, mesher::SweepLeftOut::SurfaceOnly}};
    project.meshes.push_back({.mesh = mesh, .map = map});
    project.mesh = 0;
    project.meshGeneration = 3;
    project.meshCurrent = true;
    return project;
}

Json textTree(const Project& project)
{
    auto parsed = detail::readText(fem::io::writeProject(project, "test", ProjectFormat::Text));
    REQUIRE(parsed.has_value());
    return std::move(*parsed);
}

const geom::Entity& entityOf(const geom::Drawing& drawing, std::uint64_t id)
{
    const geom::Entity* entity = drawing.find(EntityId{id});
    REQUIRE(entity != nullptr);
    return *entity;
}

template <typename T>
const T& entityAs(const geom::Drawing& drawing, std::uint64_t id)
{
    const geom::Entity& entity = entityOf(drawing, id);
    REQUIRE(std::holds_alternative<T>(entity.shape));
    return std::get<T>(entity.shape);
}

Json& bodyOf(Json& tree, std::size_t entity, const char* kind)
{
    return tree.at("drawing").at("entities").at(entity).at(kind);
}

} // namespace

TEST_CASE("REQ-027-29: a project with surfaces goes to version 11 and back in both formats",
          "[io][surface]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    CHECK(fem::io::kProjectFormatVersion >= 11);
    CHECK(detail::kBinaryFormatVersion >= 11U);
    const Project project = surfaceProject();
    const std::string file = fem::io::writeProject(project, "test", format);
    const auto opened = fem::io::readProject(file);
    const Project& read = value(opened);

    REQUIRE(read.drawing.entities().size() == 5);
    for (const std::uint64_t id : {1, 2, 3}) {
        INFO("surface " << id);
        const auto& surface = entityAs<geom::SurfaceEntity>(read.drawing, id);
        CHECK(surface == entityAs<geom::SurfaceEntity>(project.drawing, id));
        // The faces, in their order.
        CHECK(geom::surfaceSummary(surface).faces ==
              geom::surfaceSummary(entityAs<geom::SurfaceEntity>(project.drawing, id)).faces);
    }
    CHECK(geom::surfaceSummary(entityAs<geom::SurfaceEntity>(read.drawing, 1)).faces == 1);
    CHECK(geom::surfaceSummary(entityAs<geom::SurfaceEntity>(read.drawing, 2)).faces == 5);
    CHECK(entityAs<geom::SurfaceEntity>(read.drawing, 1).mesh == geom::SurfaceMeshOptions{});
    CHECK(entityAs<geom::SurfaceEntity>(read.drawing, 3).mesh == surfaceOptions());
    CHECK(entityOf(read.drawing, 3).layer == entityOf(project.drawing, 3).layer);
    CHECK(entityOf(read.drawing, 3).color == geom::Color{.r = 1, .g = 2, .b = 3});
    CHECK(entityAs<geom::SolidEntity>(read.drawing, 4).mesh.kind == geom::SolidMeshKind::Surface);
    CHECK(entityAs<geom::SolidEntity>(read.drawing, 4) ==
          entityAs<geom::SolidEntity>(project.drawing, 4));
    CHECK(entityAs<geom::SolidEntity>(read.drawing, 5).mesh == geom::SolidMeshOptions{});

    REQUIRE(read.meshes.size() == 1);
    REQUIRE(read.meshes[0].map != nullptr);
    CHECK(read.meshes[0].map->surfaceFaces == surfaceFaces());
    CHECK(read.meshes[0].map->solidsLeftOut == project.meshes[0].map->solidsLeftOut);

    // Nothing lost, nothing added: the same file when written again.
    CHECK(fem::io::writeProject(read, "test", format) == file);
}

TEST_CASE("REQ-027-29: version 11 writes the keys of the design", "[io][surface]")
{
    Json tree = textTree(surfaceProject());
    CHECK(tree.at("formatVersion") == fem::io::kProjectFormatVersion);
    // The record of an open shell: one shell, open.
    const Json& shells = bodyOf(tree, 1, "surface").at("shells");
    REQUIRE(shells.is_array());
    CHECK(shells.at(2) == 0);
    CHECK(shells.at(3) == 5);
    CHECK_FALSE(bodyOf(tree, 0, "surface").contains("mesh"));
    CHECK(bodyOf(tree, 2, "surface").at("mesh") ==
          Json::parse(R"({"size": 0.25, "element": "quad", "method": "structured"})"));
    CHECK(bodyOf(tree, 3, "solid").at("mesh") == Json::parse(R"({"kind": "surface"})"));
    CHECK_FALSE(bodyOf(tree, 4, "solid").contains("mesh"));

    const Json& map = tree.at("/meshes/0/map"_json_pointer);
    CHECK(map.at("surfaceFaces") == Json::parse(R"({
        "entity": [1, 4, 1099511627776], "face": [0, 2, 7], "offsets": [0, 2, 2, 3],
        "element": [0, 1, 1]})"));
    CHECK(map.at("solidsLeftOut") == Json::parse("[[4, 9]]"));
    // Nor what is empty.
    Project plain = surfaceProject();
    auto bare = std::make_shared<mesher::LineMeshMap>(*plain.meshes[0].map);
    bare->surfaceFaces.clear();
    plain.meshes[0].map = bare;
    CHECK_FALSE(textTree(plain).at("/meshes/0/map"_json_pointer).contains("surfaceFaces"));
}

TEST_CASE("REQ-027-29: a version 10 file opens as before", "[io][surface]")
{
    // A version 11 file without what version 10 did not have, marked 10.
    Json tree = textTree(surfaceProject());
    Json& entities = tree.at("drawing").at("entities");
    entities.erase(entities.begin(), entities.begin() + 3);
    entities.at(0).at("solid").erase("mesh");
    tree.at("/meshes/0/map"_json_pointer).erase("surfaceFaces");
    tree.at("/meshes/0/map"_json_pointer).erase("solidsLeftOut");
    tree["formatVersion"] = 10;
    const auto opened = fem::io::readProject(detail::writeText(tree));
    const Project& read = value(opened);
    REQUIRE(read.drawing.entities().size() == 2);
    for (const std::uint64_t id : {4, 5}) {
        CHECK(entityAs<geom::SolidEntity>(read.drawing, id).mesh == geom::SolidMeshOptions{});
    }
    REQUIRE(read.meshes.size() == 1);
    CHECK(read.meshes[0].map->surfaceFaces.empty());
    // Written again, the same tree but for the version.
    tree["formatVersion"] = fem::io::kProjectFormatVersion;
    CHECK(textTree(read) == tree);
}

TEST_CASE("REQ-027-29: a newer version is refused as too new", "[io][surface]")
{
    Json tree = textTree(surfaceProject());
    tree["formatVersion"] = fem::io::kProjectFormatVersion + 1;
    const auto read = fem::io::readProject(detail::writeText(tree));
    REQUIRE_FALSE(read.has_value());
    CHECK(read.error().kind == ProjectError::Kind::NewerFormat);
    CHECK(read.error().version == fem::io::kProjectFormatVersion + 1);

    const std::string binary =
        fem::io::writeProject(surfaceProject(), "test", ProjectFormat::Binary);
    const auto decoded = detail::decodeBinary(binary);
    REQUIRE(decoded.has_value());
    CHECK(decoded->version == detail::kBinaryFormatVersion);
}

TEST_CASE("REQ-027-29: bad surfaces and mesh types are refused where they are", "[io][surface]")
{
    const Json good = textTree(surfaceProject());
    const auto refused = [&](const std::string& pointer, const Json& bad, ProjectError::Kind kind,
                             const std::string& where) {
        Json tree = good;
        tree.at(Json::json_pointer(pointer)) = bad;
        const auto read = fem::io::readProject(detail::writeText(tree));
        INFO(pointer << " = " << bad.dump());
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().kind == kind);
        CHECK(read.error().where == where);
    };
    constexpr auto kBad = ProjectError::Kind::Inconsistent;
    refused("/drawing/entities/3/solid/mesh/kind", "shell", kBad,
            "/drawing/entities/3/solid/mesh/kind");
    refused("/drawing/entities/2/surface/mesh/element", "hex", kBad,
            "/drawing/entities/2/surface/mesh/element");
    refused("/drawing/entities/2/surface/mesh/size", 0.0, kBad,
            "/drawing/entities/2/surface/mesh/size");
    // The record of a solid is not a surface.
    Json solid = good;
    Json& entity = solid.at("drawing").at("entities").at(4);
    entity["surface"] = entity.at("solid");
    entity.erase("solid");
    const auto read = fem::io::readProject(detail::writeText(solid));
    REQUIRE_FALSE(read.has_value());
    CHECK(read.error().kind == kBad);
    CHECK(read.error().where == "/drawing/entities/4/surface");

    // The faces of the surfaces in the map.
    refused("/meshes/0/map/surfaceFaces/element/1", 2, kBad, "/meshes/0/map/surfaceFaces/element");
    refused("/meshes/0/map/surfaceFaces/offsets/3", 2, kBad, "/meshes/0/map/surfaceFaces/offsets");
    refused("/meshes/0/map/surfaceFaces/entity/0", 0, kBad, "/meshes/0/map/surfaceFaces/entity");
    refused("/meshes/0/map/surfaceFaces/face/0", -1, kBad, "/meshes/0/map/surfaceFaces/face");
    refused("/meshes/0/map/solidsLeftOut/0/1", 10, kBad, "/meshes/0/map/solidsLeftOut/0");
}
