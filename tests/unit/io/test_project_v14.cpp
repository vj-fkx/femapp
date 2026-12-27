// Feature 033: version 14 of the project (T03, T04).

// ---- T03 (REQ-033-13): the nodal masses. ----

#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/geom/drawing.hpp>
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
namespace nodal_mass {

namespace setup = fem::setup;
using fem::io::Project;
using fem::io::ProjectError;
using fem::io::ProjectFormat;
using Json = nlohmann::json;

Project project(bool withMass)
{
    Project out;
    std::vector<setup::Item> items;
    setup::SupportItem support{.id = setup::ItemId{1}, .targets = {}, .held = {}};
    support.targets.groups = {{.name = "base", .dimension = 0}};
    support.held[1] = true;
    items.emplace_back(support);
    if (withMass) {
        setup::NodalMassItem mass{.id = setup::ItemId{2}, .targets = {}, .data = {}};
        mass.targets.entities = {fem::geom::EntityId{7}};
        mass.targets.groups = {{.name = "tips", .dimension = 0}};
        mass.targets.nodes = {4, 9};
        mass.targets.meshGeneration = 3;
        mass.data.mass = 1.0 / 3.0;
        mass.data.inertia = Eigen::Vector3d(0.1, 0.0, 2.5);
        items.emplace_back(mass);
    }
    out.document.restore(std::move(items), 2, setup::UnitSystem::KilonewtonMetre, {}, {});
    return out;
}

Json treeOf(const Project& p)
{
    auto parsed = fem::io::detail::readText(fem::io::writeProject(p, "test", ProjectFormat::Text));
    REQUIRE(parsed.has_value());
    return std::move(*parsed);
}

} // namespace nodal_mass
} // namespace

TEST_CASE("REQ-033-13: a nodal mass goes to the project and back in both formats",
          "[io][nodal_mass]")
{
    using namespace nodal_mass;
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    CHECK(fem::io::kProjectFormatVersion >= 14);
    const std::string file = fem::io::writeProject(project(true), "test", format);
    const auto read = fem::io::readProject(file);
    REQUIRE(read.has_value());
    const setup::Item* item = read->document.find(setup::ItemId{2});
    REQUIRE(item != nullptr);
    REQUIRE(std::holds_alternative<setup::NodalMassItem>(*item));
    const auto& mass = std::get<setup::NodalMassItem>(*item);
    CHECK(mass.targets.entities == std::vector{fem::geom::EntityId{7}});
    CHECK(mass.targets.groups == std::vector<setup::GroupTarget>{{.name = "tips", .dimension = 0}});
    CHECK(mass.targets.nodes == std::vector<fem::core::ExternalId>{4, 9});
    CHECK(mass.targets.meshGeneration == 3);
    CHECK(mass.data.mass == 1.0 / 3.0);
    CHECK(mass.data.inertia == Eigen::Vector3d(0.1, 0.0, 2.5));
    CHECK(fem::io::writeProject(*read, "test", format) == file);
}

TEST_CASE("REQ-033-13: a project of version 13 opens the same", "[io][nodal_mass]")
{
    using namespace nodal_mass;
    // Without a nodal mass, the tree is the one of version 13.
    Json tree = treeOf(project(false));
    CHECK(tree.dump().find("nodalMass") == std::string::npos);
    tree["formatVersion"] = 13;
    const auto read = fem::io::readProject(fem::io::detail::writeText(tree));
    REQUIRE(read.has_value());
    CHECK(read->document.size() == 1);
    CHECK(fem::io::writeProject(*read, "test", ProjectFormat::Text) ==
          fem::io::writeProject(project(false), "test", ProjectFormat::Text));
}

TEST_CASE("REQ-033-13: a bad nodal mass is refused where it is", "[io][nodal_mass]")
{
    using namespace nodal_mass;
    const Json tree = treeOf(project(true));
    const auto refused = [&tree](const std::string& key, const Json& bad) {
        // The body of the item is the object with the mass and the inertia.
        Json changed = tree;
        const Json flat = tree.flatten();
        std::string body;
        for (const auto& [pointer, value] : flat.items()) {
            if (pointer.ends_with("/mass")) {
                body = pointer.substr(0, pointer.size() - 5);
            }
        }
        REQUIRE_FALSE(body.empty());
        const std::string where = body + '/' + key;
        changed.at(Json::json_pointer(where)) = bad;
        auto read = fem::io::readProject(fem::io::detail::writeText(changed));
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().where.starts_with(where));
        return read.error().kind;
    };
    CHECK(refused("mass", -1.0) == ProjectError::Kind::Inconsistent);
    CHECK(refused("mass", "heavy") == ProjectError::Kind::WrongType);
    CHECK(refused("inertia", Json::array({0.0, -1.0, 0.0})) == ProjectError::Kind::Inconsistent);
    CHECK(refused("inertia", Json::array({0.0, 1.0})) == ProjectError::Kind::WrongType);
}

// ---- End of the nodal masses (T03). ----
