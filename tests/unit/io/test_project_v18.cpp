// Feature 037 (T07, REQ-037-12): version 18 of the project: the mesh type
// Tetrahedra of a solid, its elements in the map and why one was left out.

#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/io/project.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>

#include <memory>
#include <string>
#include <utility>
#include <variant>

namespace {

namespace detail = fem::io::detail;
namespace geom = fem::geom;
namespace mesher = fem::mesher;
using fem::io::Project;
using fem::io::ProjectFormat;
using geom::Vec3;
using Json = nlohmann::json;

geom::EntityId add(geom::Drawing& drawing, const Vec3& corner, geom::SolidMeshKind kind)
{
    auto box = geom::makeBox(geom::WorkPlane{}, corner, Vec3(1, 1, 1), 1e-9);
    REQUIRE(box.has_value());
    box->mesh.kind = kind;
    const geom::EntityId id = drawing.nextId();
    drawing.apply({.removed = {}, .added = {{.id = id, .shape = *box}}});
    return id;
}

// A solid of each type, meshed, but for one left out.
Project tetraProject()
{
    Project project;
    add(project.drawing, Vec3(0, 0, 0), geom::SolidMeshKind::Tetrahedra);
    add(project.drawing, Vec3(0, 0, 1), geom::SolidMeshKind::Sweep);
    mesher::DrawingMeshOptions options;
    options.lines.defaults.length = 0.5;
    auto meshed = mesher::meshDrawing(project.drawing, options);
    REQUIRE(meshed.has_value());
    const geom::EntityId left =
        add(project.drawing, Vec3(5, 0, 0), geom::SolidMeshKind::Tetrahedra);
    auto map = std::make_shared<mesher::LineMeshMap>(std::move(meshed->map));
    map->solidsLeftOut = {{left, mesher::SweepLeftOut::SkinCrosses}};
    auto& stored = project.meshes.emplace_back();
    stored.mesh = std::make_shared<const fem::core::Mesh>(std::move(meshed->mesh));
    stored.map = map;
    project.mesh = 0;
    project.meshGeneration = 1;
    project.meshCurrent = true;
    return project;
}

Json treeOf(const Project& project)
{
    auto parsed = detail::readText(fem::io::writeProject(project, "test", ProjectFormat::Text));
    REQUIRE(parsed.has_value());
    return std::move(*parsed);
}

std::string kindPointer(const Json& tree)
{
    const Json flat = tree.flatten();
    for (const auto& [pointer, found] : flat.items()) {
        if (pointer.ends_with("/kind") && found == "tetrahedra") {
            return pointer;
        }
    }
    return {};
}

} // namespace

TEST_CASE("REQ-037-12: the type Tetrahedra and its mesh are kept", "[io][project][tetra]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Project project = tetraProject();
    const std::string file = fem::io::writeProject(project, "test", format);
    const auto read = fem::io::readProject(file);
    if (!read) {
        FAIL(read.error().where << ": " << read.error().detail);
    }
    REQUIRE(read->drawing.entities().size() == 3);
    for (std::size_t k = 0; k < 3; ++k) {
        CHECK(std::get<geom::SolidEntity>(read->drawing.entities()[k].shape).mesh ==
              std::get<geom::SolidEntity>(project.drawing.entities()[k].shape).mesh);
    }
    REQUIRE(read->meshes.size() == 1);
    const mesher::LineMeshMap& map = *read->meshes[0].map;
    CHECK(map.solidFaces == project.meshes[0].map->solidFaces);
    CHECK(map.solidsLeftOut == project.meshes[0].map->solidsLeftOut);
    int marked = 0;
    for (const auto& origin : map.elements) {
        marked += origin.segment == mesher::kTetrahedraSegment ? 1 : 0;
    }
    CHECK(marked > 0);
    CHECK(marked < read->meshes[0].mesh->elementCount());
    CHECK(fem::io::writeProject(*read, "test", format) == file);
}

TEST_CASE("REQ-037-12: a bad type is refused where it is, a version 17 file opens the same",
          "[io][project][tetra]")
{
    const Json good = treeOf(tetraProject());
    CHECK(good.at("formatVersion") == fem::io::kProjectFormatVersion);
    const std::string at = kindPointer(good);
    REQUIRE_FALSE(at.empty());
    Json bad = good;
    bad[Json::json_pointer(at)] = "cubes";
    const auto refused = fem::io::readProject(detail::writeText(bad));
    REQUIRE_FALSE(refused.has_value());
    CHECK(refused.error().where == at);

    Project old;
    add(old.drawing, Vec3(0, 0, 0), geom::SolidMeshKind::Sweep);
    add(old.drawing, Vec3(3, 0, 0), geom::SolidMeshKind::Surface);
    Json tree = treeOf(old);
    CHECK(kindPointer(tree).empty());
    tree.at("formatVersion") = 17;
    const auto read = fem::io::readProject(detail::writeText(tree));
    REQUIRE(read.has_value());
    CHECK(std::get<geom::SolidEntity>(read->drawing.entities()[1].shape).mesh.kind ==
          geom::SolidMeshKind::Surface);
    CHECK(treeOf(*read).at("formatVersion") == fem::io::kProjectFormatVersion);
}
