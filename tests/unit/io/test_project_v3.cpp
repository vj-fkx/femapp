// Feature 018, T23 (REQ-018-29, 30; design §5.9): the dimensions, the
// dimension styles and the current style in version 3 of the project file,
// in both formats; the version 2 converted; the readings refused.

#include "binary_format.hpp"
#include "crc32.hpp"
#include "text_format.hpp"

#include <fem/geom/dim_style.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/io/project.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <numbers>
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
using Json = nlohmann::json;

const std::filesystem::path kDataDir = std::filesystem::path(FEMAPP_TEST_DATA_DIR) / "project";

// Two lines, a circle, a second style (current) and three dimensions: one
// held by the ends of a line, one angular held by an intersection, one
// radius held radially, with a text, a moved text and an angle of text.
Project dimensioned()
{
    Project project;
    geom::Drawing& drawing = project.drawing;
    const auto add = [&drawing](geom::EntityShape shape) {
        const geom::EntityId id = drawing.nextId();
        drawing.apply({.removed = {}, .added = {{.id = id, .shape = std::move(shape)}}});
        return id;
    };
    const geom::EntityId a =
        add(geom::LineEntity{.start = geom::Vec3(0, 0, 0), .end = geom::Vec3(10, 0, 0)});
    const geom::EntityId b =
        add(geom::LineEntity{.start = geom::Vec3(0, 0, 0), .end = geom::Vec3(5, 5, 0)});
    const geom::EntityId c = add(geom::CircleEntity{.center = geom::Vec3(20, 0, 0), .radius = 2.0});
    const auto edit = geom::addDimStyle(drawing, "Metric");
    REQUIRE(edit.has_value());
    drawing.apply(*edit);
    geom::DimStyle metric = *drawing.findDimStyle("Metric");
    metric.decimals = 1;
    metric.suffix = " mm";
    metric.textAbove = false;
    const auto changed = geom::changeDimStyle(drawing, metric);
    REQUIRE(changed.has_value());
    drawing.apply(*changed);
    const auto current = geom::setCurrentDimStyle(drawing, metric.id);
    REQUIRE(current.has_value());
    drawing.apply(*current);
    using K = geom::Grip::Kind;
    geom::DimensionEntity linear{
        .kind = geom::DimensionKind::Aligned,
        .origins = {geom::Vec3(0, 0, 0), geom::Vec3(10, 0, 0)},
        .line = geom::Vec3(5, -3, 0),
        .textAt = geom::Vec3(5, -5, 0),
        .text = "<> long",
        .style = metric.id,
        .anchors = {geom::Anchor{.entity = a, .grip = K::End, .index = 0},
                    geom::Anchor{.entity = a, .grip = K::End, .index = 1}}};
    geom::DimensionEntity angular{
        .kind = geom::DimensionKind::Angular,
        .origins = {geom::Vec3(0, 0, 0), geom::Vec3(10, 0, 0), geom::Vec3(5, 5, 0)},
        .line = geom::Vec3(4, 1, 0),
        .textAngle = 0.5,
        .anchors = {geom::Anchor{.kind = geom::Anchor::Kind::Intersection, .entity = a, .other = b},
                    std::nullopt, geom::Anchor{.entity = b, .grip = K::End, .index = 1}}};
    geom::DimensionEntity radius{.kind = geom::DimensionKind::Radius,
                                 .origins = {geom::Vec3(20, 0, 0), geom::Vec3(20, 2, 0)},
                                 .line = geom::Vec3(20, 4, 0),
                                 .anchors = {geom::Anchor{.entity = c, .grip = K::Center},
                                             geom::Anchor{.kind = geom::Anchor::Kind::Radial,
                                                          .entity = c,
                                                          .angle = std::numbers::pi / 2.0}}};
    for (geom::DimensionEntity* d : {&linear, &angular, &radius}) {
        geom::refreshGraphics(*d, geom::styleOf(drawing, *d));
        add(*d);
    }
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

std::string fileOf(const Json& tree, ProjectFormat format)
{
    return format == ProjectFormat::Binary ? detail::encodeBinary(tree, "femapp 0.3.0")
                                           : detail::writeText(tree);
}

ProjectError readError(const std::string& bytes)
{
    const auto read = fem::io::readProject(bytes);
    REQUIRE_FALSE(read.has_value());
    return read.error();
}

} // namespace

TEST_CASE("dimensions and styles come back equal, in both formats", "[io][project]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Project project = dimensioned();
    const std::string file = fem::io::writeProject(project, "0.3.0", format);
    if (format == ProjectFormat::Text) {
        CHECK(treeOf(file).at("formatVersion") == fem::io::kProjectFormatVersion);
    }
    const auto read = fem::io::readProject(file);
    REQUIRE(read.has_value());
    const geom::Drawing& before = project.drawing;
    const geom::Drawing& after = read->drawing;
    CHECK(std::ranges::equal(after.dimStyles(), before.dimStyles()));
    CHECK(after.currentDimStyle() == before.currentDimStyle());
    REQUIRE(after.size() == before.size());
    for (const geom::Entity& entity : before.entities()) {
        const geom::Entity* other = after.find(entity.id);
        REQUIRE(other != nullptr);
        CHECK(other->shape.index() == entity.shape.index());
        // A dimension with its graphics too: made again from the style.
        if (const auto* d = std::get_if<geom::DimensionEntity>(&entity.shape)) {
            CHECK(std::get<geom::DimensionEntity>(other->shape) == *d);
        }
    }
    // The index of the anchors is rebuilt.
    CHECK(after.dimensionsOn(geom::EntityId{1}).size() == 2);
    // Written again, the same file.
    CHECK(fem::io::writeProject(*read, "0.3.0", format) == file);
}

TEST_CASE("the version 2 examples open with the Standard style only", "[io][project]")
{
    const std::string name = GENERATE("frame_v2.femapp", "frame_v2.femapp.json");
    INFO(name);
    const auto loaded = fem::io::loadProject(kDataDir / name);
    REQUIRE(loaded.has_value());
    const geom::Drawing& drawing = loaded->project.drawing;
    REQUIRE(drawing.dimStyles().size() == 1);
    CHECK(drawing.dimStyles().front() == geom::DimStyle{});
    CHECK(drawing.currentDimStyle() == geom::DimStyleId{});
    CHECK(std::ranges::none_of(drawing.entities(), geom::isDimension));
}

TEST_CASE("a newer version is refused", "[io][project]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    Json tree = treeOf(fem::io::writeProject(dimensioned(), "0.3.0", ProjectFormat::Text));
    constexpr int kNewer = fem::io::kProjectFormatVersion + 1;
    tree["formatVersion"] = kNewer;
    if (format == ProjectFormat::Binary) {
        // The version of the binary header, after the signature, and the
        // CRC of the header made again.
        std::string file = fem::io::writeProject(dimensioned(), "0.3.0", format);
        file[8] = static_cast<char>(kNewer);
        const auto headerSize = static_cast<std::size_t>(static_cast<std::uint8_t>(file[12]));
        const std::uint32_t crc =
            detail::crc32({reinterpret_cast<const std::uint8_t*>(file.data()), headerSize - 4});
        for (std::size_t k = 0; k < 4; ++k) {
            file[headerSize - 4 + k] = static_cast<char>(static_cast<std::uint8_t>(crc >> (8 * k)));
        }
        const ProjectError error = readError(file);
        CHECK(error.kind == ProjectError::Kind::NewerFormat);
        CHECK(error.version == kNewer);
    } else {
        const ProjectError error = readError(fileOf(tree, format));
        CHECK(error.kind == ProjectError::Kind::NewerFormat);
        CHECK(error.version == kNewer);
    }
}

TEST_CASE("a damaged dimension or style is refused with its pointer", "[io][project]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    INFO((format == ProjectFormat::Binary ? "binary" : "text"));
    const Json good = treeOf(fem::io::writeProject(dimensioned(), "0.3.0", format));
    // The entities 4, 5 and 6 are the dimensions (index 3, 4 and 5).
    const auto refused = [&](const Json& tree, ProjectError::Kind kind, const std::string& where) {
        const ProjectError error = readError(fileOf(tree, format));
        CHECK(error.kind == kind);
        CHECK(error.where == where);
    };
    using Kind = ProjectError::Kind;
    const std::string d = "/drawing/entities/3/dimension";
    {
        Json t = good;
        t["drawing"]["entities"][3]["dimension"]["style"] = 77;
        refused(t, Kind::Inconsistent, d + "/style");
    }
    {
        Json t = good;
        t["drawing"]["entities"][3]["dimension"]["anchors"][1]["entity"] = 999;
        refused(t, Kind::Inconsistent, d + "/anchors/1/entity");
    }
    {
        Json t = good;
        // An anchor on a dimension.
        t["drawing"]["entities"][3]["dimension"]["anchors"][1]["entity"] = 5;
        refused(t, Kind::Inconsistent, d + "/anchors/1/entity");
    }
    {
        Json t = good;
        t["drawing"]["entities"][4]["dimension"]["anchors"][0]["other"] = 999;
        refused(t, Kind::Inconsistent, "/drawing/entities/4/dimension/anchors/0/other");
    }
    {
        Json t = good;
        t["drawing"]["entities"][3]["dimension"]["anchors"].erase(1);
        refused(t, Kind::Inconsistent, d + "/anchors");
    }
    {
        Json t = good;
        t["drawing"]["entities"][3]["dimension"]["origins"].push_back(Json::array({1, 2, 3}));
        refused(t, Kind::Inconsistent, d + "/origins");
    }
    {
        Json t = good;
        t["drawing"]["entities"][3]["dimension"]["kind"] = "Ordinate";
        refused(t, Kind::WrongType, d + "/kind");
    }
    {
        Json t = good;
        t["drawing"]["entities"][3]["dimension"]["normal"] = Json::array({0, 0, 2});
        refused(t, Kind::Inconsistent, d + "/normal");
    }
    {
        Json t = good;
        t["drawing"]["entities"][3]["dimension"].erase("text");
        refused(t, Kind::MissingField, d + "/text");
    }
    {
        Json t = good;
        t["drawing"]["dimStyles"][1]["decimals"] = 9;
        refused(t, Kind::Inconsistent, "/drawing/dimStyles/1");
    }
    {
        Json t = good;
        t["drawing"]["dimStyles"][1]["name"] = "standard";
        refused(t, Kind::Inconsistent, "/drawing/dimStyles/1/name");
    }
    {
        Json t = good;
        t["drawing"]["dimStyles"].erase(0);
        refused(t, Kind::Inconsistent, "/drawing/dimStyles");
    }
    {
        Json t = good;
        t["drawing"]["currentDimStyle"] = 9;
        refused(t, Kind::Inconsistent, "/drawing/currentDimStyle");
    }
    {
        Json t = good;
        t["drawing"].erase("dimStyles");
        refused(t, Kind::MissingField, "/drawing/dimStyles");
    }
}
