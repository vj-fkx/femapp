// Feature 019b, T25 (REQ-019b-25, 26; design §5.8): the solids and their
// settings in version 5 of the project file, in both formats; the version
// 4 converted; a newer version refused; a damaged record refused with its
// pointer.

#include "binary_format.hpp"
#include "text_format.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/io/project.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace detail = fem::io::detail;
namespace geom = fem::geom;
using fem::io::Project;
using fem::io::ProjectError;
using fem::io::ProjectFormat;
using geom::Vec3;
using Json = nlohmann::json;

const std::filesystem::path kDataDir = std::filesystem::path(FEMAPP_TEST_DATA_DIR) / "project";
constexpr double kTol = 1e-9;

geom::SolidEntity made(const geom::SolidResult<geom::SolidEntity>& solid)
{
    REQUIRE(solid.has_value());
    return solid.value();
}

// A profile from (1, 0) to (3, 2) whose right side is a spline.
geom::RegionEntity splineProfile()
{
    const auto line = [](const Vec3& a, const Vec3& b) {
        return geom::RegionEdge{.shape = geom::LineEntity{.start = a, .end = b}, .reversed = false};
    };
    return {
        .normal = Vec3::UnitZ(),
        .loops = {{line(Vec3(1, 0, 0), Vec3(3, 0, 0)),
                   geom::RegionEdge{
                       .shape = geom::SplineEntity{.degree = 2,
                                                   .controlPoints = {Vec3(3, 0, 0), Vec3(4, 1, 0),
                                                                     Vec3(3, 2, 0)},
                                                   .knots = {0, 0, 0, 1, 1, 1}},
                       .reversed = false},
                   line(Vec3(3, 2, 0), Vec3(1, 2, 0)), line(Vec3(1, 2, 0), Vec3(1, 0, 0))}}};
}

// Solids with faces of every kind the commands make: the primitives (planes,
// a cylinder, a cone, a sphere, a torus), an oblique extrusion of a circle,
// a revolution of a spline, a fillet and a SLICE of a cone; one on a layer
// with a color of its own; settings that are not the default ones.
Project withSolids()
{
    Project project;
    geom::Drawing& drawing = project.drawing;
    const auto add = [&drawing](geom::SolidEntity solid, std::optional<geom::Color> color = {}) {
        drawing.apply(
            {.removed = {},
             .added = {{.id = drawing.nextId(), .shape = std::move(solid), .color = color}}});
    };
    const geom::WorkPlane world;
    const geom::SolidEntity box = made(geom::makeBox(world, Vec3::Zero(), Vec3(4, 2, 2), kTol));
    add(box, geom::Color{.r = 10, .g = 200, .b = 30});
    add(made(geom::makeWedge(world, Vec3(5, 0, 0), Vec3(2, 2, 1), kTol)));
    add(made(geom::makeCylinder(Vec3(10, 0, 0), Vec3(10, 0, 3), 1.0, Vec3::UnitX(), kTol)));
    const geom::SolidEntity cone =
        made(geom::makeCone(Vec3(15, 0, 0), Vec3(15, 0, 4), 2.0, 0.5, Vec3::UnitX(), kTol));
    add(cone);
    add(made(geom::makeSphere(world, Vec3(20, 0, 0), 1.5, kTol)));
    add(made(geom::makeTorus(world, Vec3(25, 0, 0), 2.0, 0.5, kTol)));
    const auto circle =
        geom::profileOf(geom::CircleEntity{.center = Vec3(30, 0, 0), .radius = 1.0}, kTol);
    REQUIRE(circle.has_value());
    add(made(geom::extrude(circle.value(), Vec3(1, 0.5, 2), kTol)));
    add(made(geom::revolve(splineProfile(), Vec3::Zero(), Vec3::UnitY(), 2.0, kTol)));
    const std::vector<int> first{0};
    add(made(geom::filletEdges(box, first, 0.5)));
    const auto pieces =
        geom::slice(cone, Vec3(15, 0, 2), Vec3(1, 0, 2).normalized(), geom::SliceKeep::Both, kTol);
    REQUIRE(pieces.has_value());
    REQUIRE(pieces->has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    for (const geom::SolidEntity& piece : **pieces) {
        add(piece);
    }
    drawing.setSolidSettings({.style = geom::VisualStyle::Wireframe,
                              .filletRadius = 0.5,
                              .chamferFirst = 0.25,
                              .chamferSecond = 0.75,
                              .isolines = 9});
    return project;
}

Json treeOf(const std::string& file)
{
    if (fem::io::projectFormatOf(file) == ProjectFormat::Binary) {
        auto decoded = detail::decodeBinary(file);
        REQUIRE(decoded.has_value());
        return std::move(decoded->tree);
    }
    auto parsed = detail::readText(file);
    REQUIRE(parsed.has_value());
    return std::move(*parsed);
}

int versionOf(const std::string& file)
{
    if (fem::io::projectFormatOf(file) == ProjectFormat::Binary) {
        auto decoded = detail::decodeBinary(file);
        REQUIRE(decoded.has_value());
        return decoded.has_value() ? static_cast<int>(decoded->version) : 0;
    }
    return treeOf(file).at("formatVersion").get<int>();
}

std::string fileBytes(const std::filesystem::path& path)
{
    std::ifstream in(path, std::ios::binary);
    REQUIRE(in);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

ProjectError readError(const std::string& bytes)
{
    const auto read = fem::io::readProject(bytes);
    REQUIRE_FALSE(read.has_value());
    return read.has_value() ? ProjectError{} : read.error();
}

} // namespace

TEST_CASE("solids and their settings come back equal, in both formats", "[io][project][solid]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Project project = withSolids();
    const std::string file = fem::io::writeProject(project, "0.5.0", format);
    CHECK(versionOf(file) == fem::io::kProjectFormatVersion);
    const auto read = fem::io::readProject(file);
    REQUIRE(read.has_value());
    const geom::Drawing& back = read->drawing;
    const geom::Drawing& was = project.drawing;

    REQUIRE(back.size() == was.size());
    for (std::size_t i = 0; i < was.size(); ++i) {
        const geom::Entity& a = was.entities()[i];
        const geom::Entity& b = back.entities()[i];
        INFO("entity " << i);
        CHECK(a.id == b.id);
        CHECK(a.layer == b.layer);
        CHECK(a.color == b.color);
        const geom::SolidSummary& sa = geom::solidSummary(std::get<geom::SolidEntity>(a.shape));
        const geom::SolidSummary& sb = geom::solidSummary(std::get<geom::SolidEntity>(b.shape));
        CHECK(std::abs(sa.volume - sb.volume) <= 1e-9 * sa.volume);
        CHECK(sa.faces == sb.faces);
        CHECK((sa.centroid - sb.centroid).norm() <= 1e-9);
    }
    CHECK(back.solidSettings() == was.solidSettings());

    // Written again, the same bytes.
    CHECK(fem::io::writeProject(*read, "0.5.0", format) == file);
}

TEST_CASE("the version 4 examples open with no solids and the default settings",
          "[io][project][solid]")
{
    const std::string name =
        GENERATE(std::string("frame_v4.femapp"), std::string("frame_v4.femapp.json"));
    const std::string bytes = fileBytes(kDataDir / name);
    CHECK(versionOf(bytes) == 4);
    const auto read = fem::io::readProject(bytes);
    REQUIRE(read.has_value());
    const geom::Drawing& drawing = read->drawing;
    CHECK(drawing.solidSettings() == geom::SolidSettings{});
    // The regions and the UCS of 019 come with it.
    std::size_t regions = 0;
    for (const geom::Entity& entity : drawing.entities()) {
        CHECK_FALSE(geom::isSolid(entity));
        regions += geom::isRegion(entity) ? 1 : 0;
    }
    CHECK(regions == 2);
    CHECK(drawing.namedUcs().size() == 2);
    CHECK(drawing.keepRegionSources());
    // Written back, a file of the current version.
    const std::string again = fem::io::writeProject(*read, "0.5.0");
    CHECK(versionOf(again) == fem::io::kProjectFormatVersion);
    CHECK(fem::io::readProject(again).has_value());
}

TEST_CASE("a version newer than the current one is refused", "[io][project]")
{
    Json tree = treeOf(fem::io::writeProject(withSolids(), "0.5.0", ProjectFormat::Text));
    tree["formatVersion"] = fem::io::kProjectFormatVersion + 1;
    const ProjectError error = readError(detail::writeText(tree));
    CHECK(error.kind == ProjectError::Kind::NewerFormat);
    CHECK(error.version == fem::io::kProjectFormatVersion + 1);
}

TEST_CASE("a damaged solid or setting is refused with its pointer", "[io][project][solid]")
{
    const Json good = treeOf(fem::io::writeProject(withSolids(), "0.5.0", ProjectFormat::Text));
    using Kind = ProjectError::Kind;
    struct Damage
    {
        const char* pointer;
        Json value;
        const char* where;
        Kind kind = Kind::Inconsistent;
    };
    const std::vector<Damage> damages{
        // The first edge of the box on a curve that is not there.
        {.pointer = "/drawing/entities/0/solid/edges/1",
         .value = 9999,
         .where = "/drawing/entities/0/solid"},
        // A kind of surface not known.
        {.pointer = "/drawing/entities/0/solid/surfaces/0/kind",
         .value = 200,
         .where = "/drawing/entities/0/solid"},
        // A face of the box taken away.
        {.pointer = "/drawing/entities/0/solid/faceTolerances",
         .value = Json::array({1e-7}),
         .where = "/drawing/entities/0/solid"},
        {.pointer = "/drawing/entities/0/solid/vertices",
         .value = "none",
         .where = "/drawing/entities/0/solid/vertices",
         .kind = Kind::WrongType},
        {.pointer = "/drawing/solids/filletRadius",
         .value = 0.0,
         .where = "/drawing/solids/filletRadius"},
        {.pointer = "/drawing/solids/isolines", .value = 2048, .where = "/drawing/solids/isolines"},
        {.pointer = "/drawing/solids/isolines",
         .value = 1.5,
         .where = "/drawing/solids/isolines",
         .kind = Kind::WrongType},
        {.pointer = "/drawing/solids/style",
         .value = "Hidden",
         .where = "/drawing/solids/style",
         .kind = Kind::WrongType},
    };
    for (const Damage& d : damages) {
        INFO(d.pointer);
        Json tree = good;
        tree[Json::json_pointer(d.pointer)] = d.value;
        const ProjectError error = readError(detail::writeText(tree));
        CHECK(error.where == d.where);
        CHECK(error.kind == d.kind);
    }
}

TEST_CASE("the solids of a drawing are written in the order of the record", "[io][project][solid]")
{
    // REQ-019b-25: the tables as the record has them, blocks in the binary.
    const Json tree = treeOf(fem::io::writeProject(withSolids(), "0.5.0"));
    const Json& solid = tree.at("drawing").at("entities").at(0).at("solid");
    CHECK(solid.at("vertices").is_binary());
    CHECK(solid.at("surfaces").at(0).at("values").is_binary());
    CHECK(solid.at("surfaces").at(0).at("kind") == 0); // a plane
}

// --- Feature 021, T08 (REQ-021-25; design §5.12): the mesh options of the
// regions in version 6.

namespace {

geom::RegionEntity square(const Vec3& at)
{
    const auto line = [](const Vec3& a, const Vec3& b) {
        return geom::RegionEdge{.shape = geom::LineEntity{.start = a, .end = b}, .reversed = false};
    };
    const Vec3 a = at;
    const Vec3 b = at + Vec3(2, 0, 0);
    const Vec3 c = at + Vec3(2, 2, 0);
    const Vec3 d = at + Vec3(0, 2, 0);
    return {.normal = Vec3::UnitZ(),
            .loops = {{line(a, b), line(b, c), line(c, d), line(d, a)}},
            .mesh = {}};
}

// Three regions: default options; picked corners with divisions,
// structured (REQ-022-21); Tri with a size of its own.
Project withRegionMesh(bool options = true)
{
    Project project;
    geom::Drawing& drawing = project.drawing;
    geom::RegionEntity plain = square(Vec3::Zero());
    geom::RegionEntity picked = square(Vec3(5, 0, 0));
    geom::RegionEntity tri = square(Vec3(10, 0, 0));
    if (options) {
        picked.mesh = {.corners = {Vec3(5, 0, 0), Vec3(7, 0, 0), Vec3(7, 2, 0), Vec3(5, 2, 0)},
                       .divisions = std::array<int, 2>{3, 7},
                       .element = geom::RegionElement::Quad,
                       .method = geom::RegionMethod::Structured,
                       .size = std::nullopt};
        tri.mesh.element = geom::RegionElement::Tri;
        tri.mesh.size = 0.5;
    }
    for (geom::RegionEntity* region : {&plain, &picked, &tri}) {
        drawing.apply({.removed = {}, .added = {{.id = drawing.nextId(), .shape = *region}}});
    }
    return project;
}

const geom::RegionEntity& regionAt(const geom::Drawing& drawing, std::size_t i)
{
    return std::get<geom::RegionEntity>(drawing.entities()[i].shape);
}

} // namespace

TEST_CASE("the mesh options of the regions come back equal, in both formats",
          "[io][project][region]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Project project = withRegionMesh();
    const std::string file = fem::io::writeProject(project, "0.6.0", format);
    CHECK(versionOf(file) == fem::io::kProjectFormatVersion);
    const auto read = fem::io::readProject(file);
    REQUIRE(read.has_value());
    REQUIRE(read->drawing.size() == 3);
    for (std::size_t i = 0; i < 3; ++i) {
        INFO("region " << i);
        CHECK(regionAt(read->drawing, i).mesh == regionAt(project.drawing, i).mesh);
    }
    CHECK(fem::io::writeProject(*read, "0.6.0", format) == file);

    // Only the options that are not the default are written.
    const Json tree = treeOf(file);
    const Json& entities = tree.at("drawing").at("entities");
    CHECK_FALSE(entities.at(0).at("region").contains("mesh"));
    const Json& picked = entities.at(1).at("region").at("mesh");
    CHECK(picked.at("corners").size() == 4);
    CHECK(picked.at("divisions") == Json::array({3, 7}));
    CHECK_FALSE(picked.contains("element"));
    CHECK(picked.at("method") == "structured");
    CHECK_FALSE(picked.contains("size"));
    const Json& tri = entities.at(2).at("region").at("mesh");
    CHECK(tri.at("element") == "tri");
    CHECK_FALSE(tri.contains("corners"));
    CHECK_FALSE(tri.contains("divisions"));
    // REQ-022-21: free is the default, not written; the size is.
    CHECK_FALSE(tri.contains("method"));
    CHECK(tri.at("size") == 0.5);
}

// REQ-022-21 (design 022 §5.10): the regions of a version 6 file were
// meshed structured (021), and stay so; their other options are kept.
TEST_CASE("the regions of version 6 open structured", "[io][project][region]")
{
    Json tree = treeOf(fem::io::writeProject(withRegionMesh(), "0.6.0", ProjectFormat::Text));
    tree["formatVersion"] = 6;
    Json& entities = tree.at("drawing").at("entities");
    for (Json& entity : entities) {
        if (entity.at("region").contains("mesh")) {
            entity.at("region").at("mesh").erase("method");
            entity.at("region").at("mesh").erase("size");
        }
    }
    const auto read = fem::io::readProject(detail::writeText(tree));
    REQUIRE(read.has_value());
    REQUIRE(read->drawing.size() == 3);
    for (std::size_t i = 0; i < 3; ++i) {
        INFO("region " << i);
        CHECK(regionAt(read->drawing, i).mesh.method == geom::RegionMethod::Structured);
        CHECK_FALSE(regionAt(read->drawing, i).mesh.size.has_value());
    }
    CHECK(regionAt(read->drawing, 1).mesh.divisions == std::array<int, 2>{3, 7});
    CHECK(regionAt(read->drawing, 2).mesh.element == geom::RegionElement::Tri);
    // Written again at version 7, with the method.
    const Json again = treeOf(fem::io::writeProject(*read, "0.7.0", ProjectFormat::Text));
    CHECK(again.at("drawing").at("entities").at(0).at("region").at("mesh").at("method") ==
          "structured");
}

// REQ-022-21: free, the default of 022, since version 5 meshed no region.
TEST_CASE("a region of version 5 has the default mesh options", "[io][project][region]")
{
    // The tree of a project without options, written as version 5.
    Json tree = treeOf(fem::io::writeProject(withRegionMesh(false), "0.5.0", ProjectFormat::Text));
    tree["formatVersion"] = 5;
    const auto read = fem::io::readProject(detail::writeText(tree));
    REQUIRE(read.has_value());
    for (std::size_t i = 0; i < 3; ++i) {
        CHECK(regionAt(read->drawing, i).mesh == geom::RegionMeshOptions{});
        CHECK(regionAt(read->drawing, i).mesh.method == geom::RegionMethod::Free);
    }
}

TEST_CASE("a project without mesh options is written as before but for the version",
          "[io][project][region]")
{
    // Version 5 had no "mesh": the tree differs only in "formatVersion".
    Json tree = treeOf(fem::io::writeProject(withRegionMesh(false), "0.6.0", ProjectFormat::Text));
    Json v5 = tree;
    v5["formatVersion"] = 5;
    const auto read = fem::io::readProject(detail::writeText(v5));
    REQUIRE(read.has_value());
    Json again = treeOf(fem::io::writeProject(*read, "0.6.0", ProjectFormat::Text));
    CHECK(again == tree);
    again.erase("formatVersion");
    v5.erase("formatVersion");
    CHECK(again == v5);
}

TEST_CASE("damaged mesh options are refused with their pointer", "[io][project][region]")
{
    const Json good = treeOf(fem::io::writeProject(withRegionMesh(), "0.6.0", ProjectFormat::Text));
    using Kind = ProjectError::Kind;
    struct Damage
    {
        const char* pointer;
        Json value;
        const char* where;
        Kind kind = Kind::Inconsistent;
    };
    const std::vector<Damage> damages{
        {.pointer = "/drawing/entities/1/region/mesh/corners",
         .value = Json::array({Json::array({5, 0, 0}), Json::array({7, 0, 0})}),
         .where = "/drawing/entities/1/region/mesh/corners"},
        {.pointer = "/drawing/entities/1/region/mesh/divisions",
         .value = Json::array({0, 2}),
         .where = "/drawing/entities/1/region/mesh/divisions/0"},
        {.pointer = "/drawing/entities/1/region/mesh/divisions",
         .value = Json::array({2}),
         .where = "/drawing/entities/1/region/mesh/divisions"},
        {.pointer = "/drawing/entities/2/region/mesh/element",
         .value = "hex",
         .where = "/drawing/entities/2/region/mesh/element"},
        // REQ-022-21: the method and the size.
        {.pointer = "/drawing/entities/1/region/mesh/method",
         .value = "delaunay",
         .where = "/drawing/entities/1/region/mesh/method"},
        {.pointer = "/drawing/entities/2/region/mesh/size",
         .value = 0.0,
         .where = "/drawing/entities/2/region/mesh/size"},
        {.pointer = "/drawing/entities/2/region/mesh/size",
         .value = -1.5,
         .where = "/drawing/entities/2/region/mesh/size"},
    };
    for (const Damage& d : damages) {
        INFO(d.pointer);
        Json tree = good;
        tree[Json::json_pointer(d.pointer)] = d.value;
        const ProjectError error = readError(detail::writeText(tree));
        CHECK(error.where == d.where);
        CHECK(error.kind == d.kind);
    }
}
