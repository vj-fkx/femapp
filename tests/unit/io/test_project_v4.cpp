// Feature 019, T25 (REQ-019-29, 30; design §5.9): the regions, the UCS and
// the option of REGION in version 4 of the project file, in both formats;
// the version 3 converted; a newer version refused.

#include "binary_format.hpp"
#include "text_format.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/io/project.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>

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

geom::RegionEdge edge(geom::EdgeShape shape, bool reversed = false)
{
    return {.shape = std::move(shape), .reversed = reversed};
}

// Regions with an edge of each kind (a line, an arc, a circle, an elliptic
// arc and a spline), on a layer with a color of their own; two named UCS,
// a third deleted (its id kept reserved), a UCS current that is not the
// World, and the option of REGION on.
Project withRegions()
{
    Project project;
    geom::Drawing& drawing = project.drawing;
    const auto add = [&drawing](geom::EntityShape shape, std::optional<geom::Color> color = {}) {
        const geom::EntityId id = drawing.nextId();
        drawing.apply(
            {.removed = {}, .added = {{.id = id, .shape = std::move(shape), .color = color}}});
        return id;
    };
    // A D shape: a line and a half circle, with a round hole.
    add(
        geom::RegionEntity{
            .normal = Vec3::UnitZ(),
            .loops = {{edge(geom::LineEntity{.start = Vec3(-2, 0, 0), .end = Vec3(2, 0, 0)}),
                       edge(geom::ArcEntity{.center = Vec3::Zero(),
                                            .radius = 2.0,
                                            .startAngle = 0.0,
                                            .endAngle = std::numbers::pi})},
                      {edge(geom::CircleEntity{.center = Vec3(0, 1, 0), .radius = 0.5}, true)}}},
        geom::Color{.r = 10, .g = 200, .b = 30});
    // An elliptic arc closed by a rational spline between its ends.
    geom::SplineEntity spline{.degree = 2,
                              .controlPoints = {Vec3(10, 0, 0), Vec3(13, -2, 0), Vec3(16, 0, 0)},
                              .knots = {0, 0, 0, 1, 1, 1},
                              .weights = {1.0, 0.5, 1.0}};
    add(geom::RegionEntity{.normal = Vec3::UnitZ(),
                           .loops = {{edge(geom::EllipseEntity{.center = Vec3(13, 0, 0),
                                                               .majorAxis = Vec3(3, 0, 0),
                                                               .ratio = 0.5,
                                                               .startParameter = 0.0,
                                                               .endParameter = std::numbers::pi}),
                                      edge(std::move(spline), true)}}});

    const auto save = [&drawing](const char* name, const geom::Ucs& ucs) {
        auto made = geom::saveUcs(drawing, name, ucs);
        REQUIRE(made.has_value());
        drawing.apply(*made);
    };
    const geom::Ucs turned{
        .origin = Vec3(1, 2, 3), .x = Vec3::UnitY(), .y = -Vec3::UnitX()}; // 90 degrees about Z
    save("Turned", turned);
    save("Gone", geom::Ucs{.origin = Vec3(5, 0, 0)});
    save("Side", geom::Ucs{.origin = Vec3::Zero(), .x = Vec3::UnitX(), .y = Vec3::UnitZ()});
    const geom::NamedUcs* gone = drawing.findUcs("Gone");
    REQUIRE(gone != nullptr);
    auto removed = geom::deleteUcs(drawing, gone->id);
    REQUIRE(removed.has_value());
    drawing.apply(*removed);
    drawing.setCurrentUcs(turned);
    drawing.setKeepRegionSources(true);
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

// The format version of a file: in the header of a binary one, in the tree
// of a text one.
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

bool sameUcs(const geom::Ucs& a, const geom::Ucs& b)
{
    return a.origin == b.origin && a.x == b.x && a.y == b.y;
}

} // namespace

TEST_CASE("regions and UCS come back equal, in both formats", "[io][project][region]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Project project = withRegions();
    const std::string file = fem::io::writeProject(project, "0.4.0", format);
    CHECK(versionOf(file) == 4);
    const auto read = fem::io::readProject(file);
    REQUIRE(read.has_value());
    const geom::Drawing& back = read->drawing;
    const geom::Drawing& was = project.drawing;

    REQUIRE(back.size() == was.size());
    for (std::size_t i = 0; i < was.size(); ++i) {
        const geom::Entity& a = was.entities()[i];
        const geom::Entity& b = back.entities()[i];
        CHECK(a.id == b.id);
        CHECK(a.color == b.color);
        const auto& ra = std::get<geom::RegionEntity>(a.shape);
        const auto& rb = std::get<geom::RegionEntity>(b.shape);
        CHECK(ra.normal == rb.normal);
        REQUIRE(ra.loops.size() == rb.loops.size());
        for (std::size_t l = 0; l < ra.loops.size(); ++l) {
            REQUIRE(ra.loops[l].size() == rb.loops[l].size());
            for (std::size_t e = 0; e < ra.loops[l].size(); ++e) {
                CHECK(ra.loops[l][e].reversed == rb.loops[l][e].reversed);
                CHECK(ra.loops[l][e].shape.index() == rb.loops[l][e].shape.index());
                CHECK(geom::edgeStart(ra.loops[l][e]) == geom::edgeStart(rb.loops[l][e]));
                CHECK(geom::edgeEnd(ra.loops[l][e]) == geom::edgeEnd(rb.loops[l][e]));
            }
        }
    }
    CHECK(sameUcs(back.currentUcs(), was.currentUcs()));
    REQUIRE(back.namedUcs().size() == 2);
    for (std::size_t i = 0; i < 2; ++i) {
        CHECK(back.namedUcs()[i].id == was.namedUcs()[i].id);
        CHECK(back.namedUcs()[i].name == was.namedUcs()[i].name);
        CHECK(sameUcs(back.namedUcs()[i].ucs, was.namedUcs()[i].ucs));
    }
    // The id of the deleted one stays reserved.
    CHECK(back.lastUcsId() == 3);
    CHECK(back.keepRegionSources());

    // Written again, the same bytes.
    CHECK(fem::io::writeProject(*read, "0.4.0", format) == file);
}

TEST_CASE("the version 3 examples open with the World and the option off", "[io][project]")
{
    const std::string name =
        GENERATE(std::string("frame_v3.femapp"), std::string("frame_v3.femapp.json"));
    const std::string bytes = fileBytes(kDataDir / name);
    CHECK(versionOf(bytes) == 3);
    const auto read = fem::io::readProject(bytes);
    REQUIRE(read.has_value());
    const geom::Drawing& drawing = read->drawing;
    CHECK(drawing.currentUcs().isWorld(0.0));
    CHECK(drawing.namedUcs().empty());
    CHECK(drawing.lastUcsId() == 0);
    CHECK_FALSE(drawing.keepRegionSources());
    // The dimensions of 018 come with it.
    std::size_t dimensions = 0;
    for (const geom::Entity& entity : drawing.entities()) {
        dimensions += geom::isDimension(entity) ? 1 : 0;
    }
    CHECK(dimensions == 3);
    // Written back, a file of version 4.
    const std::string again = fem::io::writeProject(*read, "0.4.0");
    CHECK(versionOf(again) == 4);
    CHECK(fem::io::readProject(again).has_value());
}

TEST_CASE("version 5 is refused", "[io][project]")
{
    Json tree = treeOf(fem::io::writeProject(withRegions(), "0.4.0", ProjectFormat::Text));
    tree["formatVersion"] = 5;
    const ProjectError error = readError(detail::writeText(tree));
    CHECK(error.kind == ProjectError::Kind::NewerFormat);
    CHECK(error.version == 5);
}

TEST_CASE("a damaged region or UCS is refused with its pointer", "[io][project][region]")
{
    const Json good = treeOf(fem::io::writeProject(withRegions(), "0.4.0", ProjectFormat::Text));
    using Kind = ProjectError::Kind;
    struct Damage
    {
        const char* pointer;
        Json value;
        const char* where;
        Kind kind = Kind::Inconsistent;
    };
    const auto damage = [](const char* pointer, Json value, const char* where,
                           Kind kind = Kind::Inconsistent) {
        return Damage{.pointer = pointer, .value = std::move(value), .where = where, .kind = kind};
    };
    const std::vector<Damage> damages{
        damage("/drawing/entities/0/region/loops", Json::array(),
               "/drawing/entities/0/region/loops"),
        damage("/drawing/entities/0/region/loops/1", Json::array(),
               "/drawing/entities/0/region/loops/1"),
        damage("/drawing/entities/0/region/normal", Json::array({0.0, 0.0, 0.0}),
               "/drawing/entities/0/region/normal"),
        damage("/drawing/entities/0/region/loops/0/0",
               Json{{"reversed", false}, {"point", {{"position", {0.0, 0.0, 0.0}}}}},
               "/drawing/entities/0/region/loops/0/0/point", Kind::WrongType),
        damage("/drawing/ucs/current/x", Json::array({2.0, 0.0, 0.0}), "/drawing/ucs/current"),
        damage("/drawing/ucs/named/1/name", "turned", "/drawing/ucs/named/1/name"),
        damage("/drawing/ucs/named/0/name", "WORLD", "/drawing/ucs/named/0/name"),
        damage("/drawing/ucs/lastId", 1, "/drawing/ucs/named/1/id"),
    };
    for (const Damage& d : damages) {
        INFO(d.pointer);
        Json tree = good;
        tree[Json::json_pointer(d.pointer)] = d.value;
        const ProjectError error = readError(detail::writeText(tree));
        CHECK(error.kind == d.kind);
        CHECK(error.where == d.where);
    }
    // Missing: the option of REGION.
    Json tree = good;
    tree["drawing"].erase("keepRegionSources");
    CHECK(readError(detail::writeText(tree)).where == "/drawing/keepRegionSources");
}
