// Feature 036 (T05, REQ-036-09): version 17 of the project: the connections to
// solids, and the offset of a beam along the normal of a shell.

#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/core/model.hpp>
#include <fem/io/project.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/units.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>

#include <Eigen/Core>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace core = fem::core;
namespace detail = fem::io::detail;
namespace geom = fem::geom;
namespace setup = fem::setup;
using fem::io::Project;
using fem::io::ProjectFormat;
using Json = nlohmann::json;

constexpr setup::ItemId kAll{1};
constexpr setup::ItemId kNamed{2};
constexpr setup::ItemId kOffset{3};
constexpr setup::ItemId kPlainOffset{4};

Project mixedProject()
{
    std::vector<setup::Item> items;
    items.emplace_back(setup::SolidConnectionItem{
        .id = kAll, .targets = {}, .data = {.nodes = {}, .all = true, .reach = 0.1 / 3.0}});
    setup::SolidConnectionItem named{
        .id = kNamed, .targets = {}, .data = {.kind = core::ConnectionKind::Hinge}};
    named.targets.entities = {geom::EntityId{4}};
    named.targets.surfaceEdges = {{.surface = geom::EntityId{7}, .edge = 2}};
    items.emplace_back(named);
    setup::OffsetItem offset;
    offset.id = kOffset;
    offset.targets.entities = {geom::EntityId{5}};
    offset.data.start = Eigen::Vector3d(0.1, 0.2, 0.3);
    offset.data.alongNormal = -0.7 / 3.0;
    items.emplace_back(offset);
    offset.id = kPlainOffset;
    offset.data.alongNormal = 0.0;
    items.emplace_back(offset);
    Project project;
    project.document.restore(std::move(items), 4, setup::UnitSystem::KilonewtonMetre, std::nullopt,
                             {});
    return project;
}

Json treeOf(const Project& project)
{
    auto parsed = detail::readText(fem::io::writeProject(project, "test", ProjectFormat::Text));
    REQUIRE(parsed.has_value());
    return std::move(*parsed);
}

template <typename Item>
const Item& itemOf(const Project& project, setup::ItemId id)
{
    const setup::Item* item = project.document.find(id);
    REQUIRE(item != nullptr);
    return std::get<Item>(*item);
}

} // namespace

TEST_CASE("REQ-036-09: the connections and the offset are kept", "[io][project][mixed]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Project project = mixedProject();
    const std::string file = fem::io::writeProject(project, "test", format);
    const auto read = fem::io::readProject(file);
    if (!read) {
        FAIL(read.error().where << ": " << read.error().detail);
    }
    const auto& all = itemOf<setup::SolidConnectionItem>(*read, kAll);
    CHECK(all.data.all);
    CHECK(all.data.kind == core::ConnectionKind::Rigid);
    CHECK(all.data.reach == 0.1 / 3.0);
    CHECK(all.targets.empty());
    const auto& named = itemOf<setup::SolidConnectionItem>(*read, kNamed);
    CHECK_FALSE(named.data.all);
    CHECK(named.data.kind == core::ConnectionKind::Hinge);
    CHECK(named.targets == itemOf<setup::SolidConnectionItem>(project, kNamed).targets);
    CHECK(itemOf<setup::OffsetItem>(*read, kOffset).data.alongNormal == -0.7 / 3.0);
    CHECK(itemOf<setup::OffsetItem>(*read, kPlainOffset).data.alongNormal == 0.0);
    CHECK(fem::io::writeProject(*read, "test", format) == file);
}

TEST_CASE("REQ-036-09: a bad connection is refused where it is", "[io][project][mixed]")
{
    const Json good = treeOf(mixedProject());
    REQUIRE(good.at("formatVersion") == fem::io::kProjectFormatVersion);
    std::string at;
    const Json flat = good.flatten();
    for (const auto& [pointer, found] : flat.items()) {
        if (pointer.ends_with("/reach") && found == 0.1 / 3.0) {
            at = pointer.substr(0, pointer.rfind('/'));
        }
    }
    REQUIRE_FALSE(at.empty());
    const std::vector<std::pair<std::string, Json>> bad = {
        {"/reach", -1.0}, {"/reach", "far"}, {"/kind", "Glued"}, {"/all", 1}};
    for (const auto& [key, value] : bad) {
        INFO(key << " = " << value.dump());
        Json tree = good;
        tree[Json::json_pointer(at + key)] = value;
        const auto read = fem::io::readProject(detail::writeText(tree));
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().where == at + key);
    }
}

TEST_CASE("REQ-036-09: a version 16 file opens the same", "[io][project][mixed]")
{
    // What version 16 could have: an offset without the normal.
    Project project;
    std::vector<setup::Item> items;
    setup::OffsetItem offset;
    offset.id = kOffset;
    offset.targets.entities = {geom::EntityId{5}};
    offset.data.end = Eigen::Vector3d(0.0, 0.0, -0.4);
    items.emplace_back(offset);
    project.document.restore(std::move(items), 4, setup::UnitSystem::KilonewtonMetre, std::nullopt,
                             {});
    Json tree = treeOf(project);
    const std::string text = tree.dump();
    CHECK(text.find("alongNormal") == std::string::npos);
    CHECK(text.find("solidConnection") == std::string::npos);
    tree.at("formatVersion") = 16;
    const auto read = fem::io::readProject(detail::writeText(tree));
    REQUIRE(read.has_value());
    CHECK(itemOf<setup::OffsetItem>(*read, kOffset).data.end == offset.data.end);
    CHECK(treeOf(*read).at("formatVersion") == fem::io::kProjectFormatVersion);
}
