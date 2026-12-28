#include "frame_document.hpp"

#include <fem/core/static_analysis.hpp>
#include <fem/geom/solid.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/convert.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// Feature 036, T04: REQ-036-02, 04, 07. A block with a column and a wall drawn
// on it, and a slab with ribs, from the drawing to the results.

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using Catch::Approx;
using fem::geom::Drawing;
using fem::geom::EntityId;
using fem::geom::Vec3;
using fem::setup::test::entities;

EntityId add(Drawing& drawing, fem::geom::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    fem::geom::DrawingEdit edit;
    edit.added.push_back(fem::geom::Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
}

fem::geom::RegionEntity quadrangle(const std::vector<Vec3>& p)
{
    fem::geom::RegionEntity region;
    fem::geom::RegionLoop loop;
    for (std::size_t k = 0; k < p.size(); ++k) {
        loop.push_back({.shape = fem::geom::LineEntity{.start = p[k], .end = p[(k + 1) % p.size()]},
                        .reversed = false});
    }
    region.loops.push_back(std::move(loop));
    region.normal = (p[1] - p[0]).cross(p[2] - p[1]).normalized();
    region.mesh.method = fem::geom::RegionMethod::Structured;
    region.mesh.element = fem::geom::RegionElement::Quad;
    return region;
}

s::MeshContext meshed(const Drawing& drawing, double size)
{
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = size;
    auto result = fem::mesher::meshDrawing(drawing, options);
    REQUIRE(result.has_value());
    s::MeshContext mesh;
    mesh.mesh = std::make_shared<const c::Mesh>(std::move(result->mesh));
    mesh.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(result->map));
    mesh.generation = 1;
    return mesh;
}

s::ItemId added(s::Document& document, s::Item item)
{
    return fem::setup::test::added(document, s::addItem(document, std::move(item)));
}

// The errors of the check, one per line.
std::string errors(const s::Document& document, const Drawing& drawing, const s::MeshContext& mesh,
                   s::ItemId load)
{
    std::string text;
    for (const s::BuildIssue& issue : s::checkModel(document, drawing, mesh, {.item = load})) {
        if (issue.severity == s::Severity::Error) {
            text += std::to_string(static_cast<int>(issue.kind)) + ": " + issue.detail + "\n";
        }
    }
    return text;
}

struct Common
{
    Drawing drawing;
    s::Document document;
    s::ItemId load{};

    Common()
    {
        added(document,
              s::MaterialItem{
                  .id = {},
                  .data = {.name = "concrete", .youngsModulus = 3.0e7, .poissonsRatio = 0.2},
                  .standard = {},
                  .grade = {},
                  .properties = {}});
        c::Section section{.name = "square"};
        section.area = 0.09;
        section.inertiaY = section.inertiaZ = 0.3 * 0.3 * 0.3 * 0.3 / 12.0;
        section.torsionConstant = 0.1406 * 0.3 * 0.3 * 0.3 * 0.3;
        added(document, s::SectionItem{.id = {}, .data = section});
        load = added(document, s::LoadCase{.id = {}, .name = "Q"});
    }
    void bars(EntityId id)
    {
        added(document, s::BarAssignment{.id = {},
                                         .targets = entities({id}),
                                         .data = {.elements = {},
                                                  .kind = c::ElementKind::Beam3D,
                                                  .material = "concrete",
                                                  .section = "square"}});
    }
    void shells(EntityId id, double thickness)
    {
        s::ShellAssignmentItem item;
        item.targets = entities({id});
        item.data.material = "concrete";
        item.data.thickness = thickness;
        added(document, item);
    }
    void hold(s::Targets targets, bool turns)
    {
        s::SupportItem item;
        item.targets = std::move(targets);
        item.held = {true, true, true, turns, turns, turns, false, false};
        added(document, item);
    }
    s::ItemId force(EntityId point, const Eigen::Vector3d& value)
    {
        return added(document, s::LoadItem{.id = {},
                                           .loadCase = load,
                                           .targets = entities({point}),
                                           .action = c::NodalForce{.nodes = {}, .force = value}});
    }
};

// A block of 2 x 2 x 1 held below, a column 3 high on its top and a wall.
struct Footing : Common
{
    EntityId block{};
    EntityId column{};
    EntityId top{};
    EntityId wall{};
    s::MeshContext mesh;

    Footing()
    {
        auto made = fem::geom::makeBox({}, Vec3::Zero(), Vec3(2, 2, 1), 1e-9);
        REQUIRE(made.has_value());
        block = add(drawing, *made);
        column = add(drawing,
                     fem::geom::LineEntity{.start = Vec3(0.7, 0.6, 1), .end = Vec3(0.7, 0.6, 4)});
        top = add(drawing, fem::geom::PointEntity{.position = Vec3(0.7, 0.6, 4)});
        wall =
            add(drawing,
                quadrangle({Vec3(0, 1.5, 1), Vec3(2, 1.5, 1), Vec3(2, 1.5, 3), Vec3(0, 1.5, 3)}));
        s::SolidAssignmentItem solid;
        solid.targets = entities({block});
        solid.data.material = "concrete";
        added(document, solid);
        bars(column);
        shells(wall, 0.2);
        force(top, {10.0, 0.0, 0.0});
        mesh = meshed(drawing, 0.45);
        s::Targets base;
        base.meshGeneration = mesh.generation;
        for (c::NodeIndex n = 0; n < mesh.mesh->nodeCount(); ++n) {
            if (std::abs(mesh.mesh->nodeCoordinates(n).z()) < 1e-9) {
                base.nodes.push_back(mesh.mesh->nodeId(n));
            }
        }
        hold(base, false);
    }
    [[nodiscard]] double drift(const c::StaticResult& result) const
    {
        for (c::NodeIndex n = 0; n < mesh.mesh->nodeCount(); ++n) {
            if ((mesh.mesh->nodeCoordinates(n) - Vec3(0.7, 0.6, 4)).norm() < 1e-9) {
                return result.displacements[static_cast<std::size_t>(n)].x();
            }
        }
        FAIL("no node at the top");
        return 0.0;
    }
};

} // namespace

TEST_CASE("REQ-036-02: a column and a wall drawn on a block, joined to it", "[setup][mixed]")
{
    Footing f;
    // 10 x 3^3 / 3 E I, fixed at the block, which gives a little.
    const double fixed = 10.0 * 27.0 / (3.0 * 3.0e7 * 0.3 * 0.3 * 0.3 * 0.3 / 12.0);
    SECTION("all of them")
    {
        added(f.document, s::SolidConnectionItem{.id = {}, .targets = {}, .data = {.all = true}});
    }
    SECTION("by name")
    {
        added(f.document,
              s::SolidConnectionItem{.id = {}, .targets = entities({f.column, f.wall})});
    }
    INFO(errors(f.document, f.drawing, f.mesh, f.load));
    REQUIRE(errors(f.document, f.drawing, f.mesh, f.load).empty());
    const auto built = s::buildModel(f.document, f.drawing, f.mesh, {.item = f.load});
    REQUIRE(built.model.solidConnections.size() == 1);
    // The foot of the column and the lower edge of the wall.
    const auto joined = c::connectedNodes(built.model);
    CHECK(joined.size() > 4);
    for (const c::NodeIndex n : joined) {
        CHECK(std::abs(f.mesh.mesh->nodeCoordinates(n).z() - 1.0) < 1e-9);
    }
    const auto result = c::runLinearStatic(built.model);
    if (!result) {
        FAIL(result.error().message);
    }
    const double drift = f.drift(*result);
    CHECK(drift > fixed);
    CHECK(drift < 1.1 * fixed);
}

TEST_CASE("REQ-036-04: a connection of a line that touches no solid is refused", "[setup][mixed]")
{
    Footing f;
    const EntityId away =
        add(f.drawing, fem::geom::LineEntity{.start = Vec3(5, 0, 0), .end = Vec3(5, 0, 2)});
    f.bars(away);
    f.mesh = meshed(f.drawing, 0.45);
    added(f.document, s::SolidConnectionItem{.id = {}, .targets = entities({away})});
    const std::string text = errors(f.document, f.drawing, f.mesh, f.load);
    INFO(text);
    CHECK(text.find("is 3 away") != std::string::npos);
}

TEST_CASE("REQ-036-07: a slab with a rib moved below it along its normal", "[setup][mixed]")
{
    // A strip 6 x 1 x 0.1 with a rib 0.3 x 0.3 below, held at its start.
    Common m;
    const EntityId slab = add(
        m.drawing, quadrangle({Vec3(0, 0, 0), Vec3(6, 0, 0), Vec3(6, 0.5, 0), Vec3(0, 0.5, 0)}));
    const EntityId other = add(
        m.drawing, quadrangle({Vec3(0, 0.5, 0), Vec3(6, 0.5, 0), Vec3(6, 1, 0), Vec3(0, 1, 0)}));
    const EntityId rib =
        add(m.drawing, fem::geom::LineEntity{.start = Vec3(0, 0.5, 0), .end = Vec3(6, 0.5, 0)});
    const EntityId tip = add(m.drawing, fem::geom::PointEntity{.position = Vec3(6, 0.5, 0)});
    m.shells(slab, 0.1);
    m.shells(other, 0.1);
    m.bars(rib);
    s::OffsetItem offset;
    offset.targets = entities({rib});
    offset.data.alongNormal = -0.2;
    added(m.document, offset);
    s::Targets start;
    start.regionEdges = {{.region = slab, .loop = 0, .edge = 3},
                         {.region = other, .loop = 0, .edge = 3}};
    m.hold(start, true);
    m.force(tip, {0.0, 0.0, -1.0});
    const s::MeshContext mesh = meshed(m.drawing, 0.25);
    INFO(errors(m.document, m.drawing, mesh, m.load));
    REQUIRE(errors(m.document, m.drawing, mesh, m.load).empty());
    const auto built = s::buildModel(m.document, m.drawing, mesh, {.item = m.load});
    const auto result = c::runLinearStatic(built.model);
    if (!result) {
        FAIL(result.error().message);
    }
    double lowest = 0.0;
    for (const auto& u : result->displacements) {
        lowest = std::min(lowest, u.z());
    }
    const double centroid = -0.2 * 0.09 / 0.19;
    const double inertia = 0.001 / 12.0 + 0.1 * centroid * centroid + 0.0081 / 12.0 +
                           0.09 * (-0.2 - centroid) * (-0.2 - centroid);
    CHECK(-lowest == Approx(216.0 / (3.0 * 3.0e7 * inertia)).epsilon(0.05));
}

TEST_CASE("REQ-036-10: a connection is edited, converted and undone like the others",
          "[setup][mixed]")
{
    s::Document document;
    const s::ItemId all = added(
        document, s::SolidConnectionItem{
                      .id = {}, .targets = {}, .data = {.nodes = {}, .all = true, .reach = 0.02}});
    // A named one does not take the place of the one of everything.
    const auto named =
        s::assign(document, s::SolidConnectionItem{.id = {},
                                                   .targets = entities({EntityId{4}, EntityId{5}}),
                                                   .data = {.kind = c::ConnectionKind::Hinge}});
    REQUIRE(named.has_value());
    document.apply(*named);
    CHECK(document.size() == 2);
    REQUIRE(document.find(all) != nullptr);
    // One entity, one named connection.
    const auto again =
        s::assign(document, s::SolidConnectionItem{.id = {}, .targets = entities({EntityId{4}})});
    REQUIRE(again.has_value());
    document.apply(*again);
    CHECK(document.size() == 3);
    document.revert(*again);
    CHECK(document.size() == 2);
    CHECK_FALSE(s::assign(document, s::SolidConnectionItem{}).has_value());

    s::Item item = *document.find(all);
    s::convertItem(item, s::UnitSystem::KilonewtonMetre, s::UnitSystem::NewtonMillimetre);
    CHECK(std::get<s::SolidConnectionItem>(item).data.reach == Approx(20.0));
    s::OffsetItem offset;
    offset.data.alongNormal = -0.2;
    item = offset;
    s::convertItem(item, s::UnitSystem::KilonewtonMetre, s::UnitSystem::NewtonMillimetre);
    CHECK(std::get<s::OffsetItem>(item).data.alongNormal == Approx(-200.0));
}
