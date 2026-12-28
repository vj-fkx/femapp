#include "frame_document.hpp"
#include "symbol_builder.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/surface.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/render/region_edge_pick.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <utility>
#include <variant>
#include <vector>

// Feature 010, T21 (design §5.6): REQ-010-09, 22. The symbols of the
// active case, on the drawing before MESH and on the mesh after it.

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::geom::Drawing;
using fem::geom::EntityId;
using fem::geom::Vec3;

EntityId addEntity(Drawing& drawing, fem::geom::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    fem::geom::DrawingEdit edit;
    edit.added.push_back(fem::geom::Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
}

s::ItemId added(s::Document& document, const s::EditResult& edit)
{
    REQUIRE(edit.has_value());
    document.apply(*edit);
    return s::idOf(edit->added.empty() ? s::Item{} : edit->added.front());
}

s::Targets on(std::vector<EntityId> ids)
{
    s::Targets t;
    t.entities = std::move(ids);
    return t;
}

// A column and a beam, pinned at the base, a force at the top and a load
// along the beam.
struct Portal
{
    Drawing drawing;
    EntityId column{};
    EntityId beam{};
    EntityId base{};
    EntityId top{};
    s::Document document;
    s::ItemId loadCase{};
};

void build(Portal& p)
{
    p.column =
        addEntity(p.drawing, fem::geom::LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(0, 3, 0)});
    p.beam =
        addEntity(p.drawing, fem::geom::LineEntity{.start = Vec3(0, 3, 0), .end = Vec3(4, 3, 0)});
    p.base = addEntity(p.drawing, fem::geom::PointEntity{.position = Vec3(0, 0, 0)});
    p.top = addEntity(p.drawing, fem::geom::PointEntity{.position = Vec3(0, 3, 0)});
    s::Document& d = p.document;
    // The model built on the mesh keeps only assignments it can analyse.
    added(d,
          s::addItem(d, s::MaterialItem{
                            .id = {},
                            .data = {.name = "steel", .youngsModulus = 2.0e8, .poissonsRatio = 0.3},
                            .standard = {},
                            .grade = {},
                            .properties = {}}));
    added(d, s::addItem(d, s::SectionItem{.id = {},
                                          .data = {.name = "bar",
                                                   .shape = c::Rectangle{.b = 0.3, .h = 0.5}}}));
    added(d, s::assign(d, s::BarAssignment{.id = {},
                                           .targets = on({p.column, p.beam}),
                                           .data = {.elements = {},
                                                    .kind = c::ElementKind::Beam2D,
                                                    .material = "steel",
                                                    .section = "bar"}}));
    s::SupportItem pinned{.id = {}, .targets = on({p.base}), .held = {}};
    pinned.held[static_cast<std::size_t>(c::DofType::U)] = true;
    pinned.held[static_cast<std::size_t>(c::DofType::V)] = true;
    added(d, s::assign(d, pinned));
    p.loadCase = added(
        d, s::addItem(d, s::LoadCase{.id = {}, .name = "live", .standard = {}, .category = {}}));
    added(d,
          s::addItem(d, s::LoadItem{.id = {},
                                    .loadCase = p.loadCase,
                                    .targets = on({p.top}),
                                    .action = c::NodalForce{.nodes = {}, .force = Vec3(5, 0, 0)}}));
    added(d, s::addItem(d, s::LoadItem{.id = {},
                                       .loadCase = p.loadCase,
                                       .targets = on({p.beam}),
                                       .action = c::DistributedLoad{.elements = {},
                                                                    .startValue = Vec3(0, -2, 0),
                                                                    .endValue = Vec3(0, -2, 0)}}));
}

double lengthOf(const fem::render::SymbolSet& set)
{
    double total = 0.0;
    for (const auto& l : set.distributed) {
        total += (l.to - l.from).norm();
    }
    return total;
}

} // namespace

TEST_CASE("the symbols of a model before MESH", "[app][symbols]")
{
    Portal p;
    build(p);
    const auto set = fem::app::buildSymbols(p.document, p.drawing, {}, {});
    REQUIRE(set.supports.size() == 1);
    CHECK(set.supports.front().at == Vec3(0, 0, 0));
    CHECK(set.supports.front().planar);
    CHECK(fem::render::supportShape(set.supports.front().held, true).glyph ==
          fem::render::SupportGlyph::Pinned);
    REQUIRE(set.forces.size() == 1);
    CHECK(set.forces.front().vector == Vec3(5, 0, 0));
    REQUIRE(set.distributed.size() == 1);
    CHECK(std::abs(lengthOf(set) - 4.0) <= 1e-12);
    CHECK(set.axes.empty());

    // REQ-010-09: the axes of all the beams, or of the selected one.
    const auto all = fem::app::buildSymbols(p.document, p.drawing, {},
                                            {.axes = fem::app::AxesShown::All,
                                             .axesOf = {},
                                             .loadsShown = true,
                                             .reactionForces = {},
                                             .reactionMoments = {}});
    CHECK(all.axes.size() == 2);
    const auto one = fem::app::buildSymbols(p.document, p.drawing, {},
                                            {.axes = fem::app::AxesShown::Selected,
                                             .axesOf = on({p.beam}),
                                             .loadsShown = true,
                                             .reactionForces = {},
                                             .reactionMoments = {}});
    REQUIRE(one.axes.size() == 1);
    CHECK(one.axes.front().at == Vec3(2, 3, 0));
    CHECK((one.axes.front().axes.col(0) - Vec3::UnitX()).norm() <= 1e-12);
}

TEST_CASE("the symbols of a model on its mesh, for a combination", "[app][symbols]")
{
    Portal p;
    build(p);
    auto meshed = fem::mesher::meshLines(p.drawing);
    REQUIRE(meshed.has_value());
    s::MeshContext mesh;
    mesh.mesh = std::make_shared<const c::Mesh>(std::move(meshed->mesh));
    mesh.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(meshed->map));
    mesh.generation = 1;
    mesh.drawingRevision = p.drawing.revision();

    const auto set = fem::app::buildSymbols(p.document, p.drawing, mesh,
                                            {.axes = fem::app::AxesShown::All,
                                             .axesOf = {},
                                             .loadsShown = true,
                                             .reactionForces = {},
                                             .reactionMoments = {}});
    REQUIRE(set.supports.size() == 1);
    CHECK(set.supports.front().at == Vec3(0, 0, 0));
    REQUIRE(set.forces.size() == 1);
    CHECK(set.forces.front().at == Vec3(0, 3, 0));
    // One distributed load per element of the beam, covering it.
    CHECK_FALSE(set.distributed.empty());
    CHECK(std::abs(lengthOf(set) - 4.0) <= 1e-9);
    std::size_t bars = 0;
    for (int e = 0; e < mesh.mesh->elementCount(); ++e) {
        bars += mesh.mesh->elementType(e) == c::ElementType::Line2 ||
                        mesh.mesh->elementType(e) == c::ElementType::Line3
                    ? 1
                    : 0;
    }
    CHECK(set.axes.size() == bars);

    // A combination: 1.5 times the case.
    s::Document& d = p.document;
    const s::ItemId combination = added(
        d, s::addItem(d, s::Combination{.id = {}, .name = "ULS", .terms = {{p.loadCase, 1.5}}}));
    added(d, s::setActiveCase(d, combination));
    const auto factored = fem::app::buildSymbols(d, p.drawing, mesh, {});
    REQUIRE(factored.forces.size() == 1);
    CHECK((factored.forces.front().vector - Vec3(7.5, 0, 0)).norm() <= 1e-12);
    const auto beforeMesh = fem::app::buildSymbols(d, p.drawing, {}, {});
    REQUIRE(beforeMesh.distributed.size() == 1);
    CHECK((beforeMesh.distributed.front().startValue - Vec3(0, -3, 0)).norm() <= 1e-12);
}

// REQ-012-03, 16: while a result is shown, the loads go, the supports stay,
// and the reactions come in their sense, the arrows ending at the nodes.
TEST_CASE("the symbols while a result is shown", "[app][symbols]")
{
    fem::setup::test::Frame frame;
    fem::setup::test::Setup setup;
    fem::setup::test::drawFrame(frame);
    fem::setup::test::prepare(setup, frame);
    const s::MeshContext mesh = fem::setup::test::meshOf(frame.drawing);
    const auto outcome = s::runCase(setup.document, frame.drawing, mesh, setup.loadCase, {});
    REQUIRE(outcome.result.has_value());
    const s::AnalysisResult& result = outcome.result.value_or(s::AnalysisResult{});
    const auto* solved = std::get_if<c::StaticResult>(&result.data);
    REQUIRE(solved != nullptr);

    const fem::app::ReactionSymbols reactions = fem::app::reactionSymbols(result);
    // Three fixed bases of a 2D frame: Fx, Fy and Mz at each.
    CHECK(reactions.forces.size() == 6);
    CHECK(reactions.moments.size() == 3);
    Vec3 sum = Vec3::Zero();
    for (const auto& f : reactions.forces) {
        sum += f.vector;
        CHECK(std::abs(f.at.y()) == 0.0); // at the bases
    }
    Vec3 total = Vec3::Zero();
    for (const c::NodeIndex node : result.supported) {
        total += solved->reactions[static_cast<std::size_t>(node)];
    }
    CHECK((sum - total).norm() <= 1e-12 * total.norm());
    CHECK((sum + solved->appliedForce).norm() <= 1e-9 * solved->appliedForce.norm());

    fem::app::SymbolOptions options;
    options.loadsShown = false;
    options.reactionForces = reactions.forces;
    options.reactionMoments = reactions.moments;
    const auto shown = fem::app::buildSymbols(setup.document, frame.drawing, mesh, options);
    CHECK(shown.supports.size() == 3);
    CHECK(shown.forces.empty());
    CHECK(shown.moments.empty());
    CHECK(shown.distributed.empty());
    CHECK(shown.reactionForces.size() == 6);
    CHECK(shown.reactionMoments.size() == 3);
    // Without the result: the load again, no reactions.
    const auto model = fem::app::buildSymbols(setup.document, frame.drawing, mesh, {});
    CHECK(model.forces.size() == 1);
    CHECK(model.reactionForces.empty());
}

TEST_CASE("REQ-033-09: a ball at each nodal mass, before and after MESH",
          "[app][symbols][nodal_mass]")
{
    Portal p;
    build(p);
    CHECK(fem::app::buildSymbols(p.document, p.drawing, {}, {}).masses.empty());
    added(p.document, s::addItem(p.document, s::NodalMassItem{.id = {},
                                                              .targets = on({p.top}),
                                                              .data = {.nodes = {}, .mass = 2.0}}));
    // Two items on the same node: one ball.
    added(p.document, s::addItem(p.document, s::NodalMassItem{.id = {},
                                                              .targets = on({p.top}),
                                                              .data = {.nodes = {}, .mass = 1.0}}));
    const auto drawn = fem::app::buildSymbols(p.document, p.drawing, {}, {});
    CHECK(drawn.masses == std::vector<Vec3>{Vec3(0, 3, 0)});
    CHECK_FALSE(drawn.empty());

    auto meshed = fem::mesher::meshLines(p.drawing);
    REQUIRE(meshed.has_value());
    s::MeshContext mesh;
    mesh.mesh = std::make_shared<const c::Mesh>(std::move(meshed->mesh));
    mesh.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(meshed->map));
    mesh.generation = 1;
    mesh.drawingRevision = p.drawing.revision();
    const auto set = fem::app::buildSymbols(p.document, p.drawing, mesh, {});
    REQUIRE(set.masses.size() == 1);
    CHECK(set.masses.front().isApprox(Vec3(0, 3, 0), 1e-12));

    // They stay when a result is shown, as the supports.
    fem::app::SymbolOptions shown;
    shown.loadsShown = false;
    CHECK(fem::app::withResults(set, shown).masses.size() == 1);
}

namespace {

// Two Quad4 side by side in the plane z = 1 (elements 1 and 2, normal +z), in
// the group "slab".
std::shared_ptr<const c::Mesh> slabMesh()
{
    c::MeshBuilder builder;
    const std::array<Vec3, 6> nodes = {Vec3(0, 0, 1), Vec3(1, 0, 1), Vec3(2, 0, 1),
                                       Vec3(0, 1, 1), Vec3(1, 1, 1), Vec3(2, 1, 1)};
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        REQUIRE(builder.addNode(static_cast<c::ExternalId>(i + 1), nodes.at(i)).has_value());
    }
    const std::array<c::ExternalId, 4> first = {1, 2, 5, 4};
    const std::array<c::ExternalId, 4> second = {2, 3, 6, 5};
    const auto a = builder.addElement(c::ElementType::Quad4, 1, first);
    const auto b = builder.addElement(c::ElementType::Quad4, 2, second);
    REQUIRE(a.has_value());
    REQUIRE(b.has_value());
    REQUIRE(builder.addGroup("slab", 2, {*a, *b}).has_value());
    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    return std::make_shared<const c::Mesh>(std::move(*mesh));
}

} // namespace

TEST_CASE("REQ-035-04: the symbols of the loads of shells", "[app][symbols][shell]")
{
    const auto mesh = slabMesh();
    const c::ElementTarget slab = c::ElementIds{{1, 2}};
    c::Model model;
    model.mesh = mesh;
    c::ShellAssignment shell;
    shell.elements = slab;
    shell.thickness = 0.1;
    model.shellAssignments = {shell};
    model.shellLoads = {
        {.elements = slab, .kind = c::FaceLoad::Kind::Pressure, .value = Vec3(3, 0, 0)}};
    model.shellEdgeLoads = {{.sides = {{.element = 1, .side = 0}},
                             .axes = c::ShellEdgeAxes::Local,
                             .force = Vec3(1, 2, 4),
                             .moment = 5.0}};
    auto set = fem::app::shellLoadSymbols(*mesh, model);
    // One arrow per element, against the normal.
    REQUIRE(set.forces.size() == 2);
    CHECK(set.forces.front().at.isApprox(Vec3(0.5, 0.5, 1), 1e-12));
    CHECK(set.forces.front().vector.isApprox(Vec3(0, 0, -3), 1e-12));
    // The side y = 0 of the first: outward -y, along x, the normal z.
    REQUIRE(set.distributed.size() == 1);
    CHECK(set.distributed.front().from.isApprox(Vec3(0, 0, 1), 1e-12));
    CHECK(set.distributed.front().to.isApprox(Vec3(1, 0, 1), 1e-12));
    CHECK(set.distributed.front().startValue.isApprox(Vec3(2, -1, 4), 1e-12));
    REQUIRE(set.moments.size() == 1);
    CHECK(set.moments.front().axis.isApprox(Vec3(5, 0, 0), 1e-12));

    // With the normal flipped the pressure turns, and the local z of the edge.
    model.shellAssignments.front().flip = true;
    model.shellLoads.push_back(
        {.elements = slab, .kind = c::FaceLoad::Kind::Traction, .value = Vec3(1, 0, 0)});
    set = fem::app::shellLoadSymbols(*mesh, model);
    REQUIRE(set.forces.size() == 4);
    CHECK(set.forces[0].vector.isApprox(Vec3(0, 0, 3), 1e-12));
    CHECK(set.forces[2].vector.isApprox(Vec3(1, 0, 0), 1e-12)); // a traction does not
    CHECK(set.distributed.front().startValue.isApprox(Vec3(2, -1, -4), 1e-12));
}

TEST_CASE("REQ-035-12: the normal and the local x of the shell assignment chosen",
          "[app][symbols][shell]")
{
    s::Document document;
    s::ShellAssignmentItem item{.id = {}, .targets = {}, .data = {}};
    item.targets.groups = {{.name = "slab", .dimension = 2}};
    item.data.thickness = 0.1;
    item.data.reference = Vec3(0, 2, 5);
    const s::ItemId id = added(document, s::assign(document, item));
    s::MeshContext context;
    context.mesh = slabMesh();
    context.generation = 1;
    const Drawing drawing;
    CHECK(fem::app::buildSymbols(document, drawing, context, {}).axes.empty());
    fem::app::SymbolOptions options;
    options.shellAxesOf = id;
    auto set = fem::app::buildSymbols(document, drawing, context, options);
    // Flat: once, whatever the elements.
    REQUIRE(set.axes.size() == 1);
    CHECK(set.axes.front().axes.col(0).isApprox(Vec3::UnitY(), 1e-12));
    CHECK(set.axes.front().axes.col(2).isApprox(Vec3::UnitZ(), 1e-12));

    item.id = id;
    item.data.flip = true;
    added(document, s::changeItem(document, item));
    set = fem::app::buildSymbols(document, drawing, context, options);
    REQUIRE(set.axes.size() == 1);
    CHECK(set.axes.front().axes.col(2).isApprox(-Vec3::UnitZ(), 1e-12));
    CHECK(set.axes.front().axes.determinant() > 0.0);
    // They stay while a result is shown.
    options.loadsShown = false;
    CHECK(fem::app::withResults(set, options).axes.size() == 1);
}

TEST_CASE("REQ-035-04, 06, 12: the symbols of a surface with shells, from the drawing",
          "[app][symbols][shell]")
{
    // A wall in x and z, 2 x 1, its mesh 4 x 2.
    Drawing drawing;
    const auto profile = fem::geom::surfaceProfileOf(
        fem::geom::LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(2, 0, 0)}, 1e-9);
    REQUIRE(profile.has_value());
    auto wall = fem::geom::extrudeSurface(*profile, Vec3(0, 0, 1), 1e-9);
    REQUIRE(wall.has_value());
    wall->mesh.element = fem::geom::RegionElement::Quad;
    wall->mesh.method = fem::geom::RegionMethod::Structured;
    const EntityId id = addEntity(drawing, *wall);
    // The top edge, and which way its curve runs.
    int top = -1;
    double way = 0.0;
    for (int e = 0; e < 4; ++e) {
        const auto points = fem::render::surfaceEdgePoints(drawing, {.surface = id, .edge = e});
        REQUIRE(points.size() >= 2);
        if (points.front().z() == 1.0 && points.back().z() == 1.0) {
            top = e;
            way = points.back().x() > points.front().x() ? 1.0 : -1.0;
        }
    }
    REQUIRE(top >= 0);
    s::Targets edge;
    edge.surfaceEdges = {{.surface = id, .edge = top}};

    s::Document d;
    added(d,
          s::addItem(d, s::MaterialItem{
                            .id = {},
                            .data = {.name = "steel", .youngsModulus = 2.0e8, .poissonsRatio = 0.3},
                            .standard = {},
                            .grade = {},
                            .properties = {}}));
    const s::ItemId shell = added(
        d, s::assign(d, s::ShellAssignmentItem{
                            .id = {},
                            .targets = on({id}),
                            .data = {.elements = {}, .material = "steel", .thickness = 0.1}}));
    s::SupportItem support{.id = {}, .targets = edge, .held = {}};
    support.held[static_cast<std::size_t>(c::DofType::W)] = true;
    added(d, s::assign(d, support));
    const s::ItemId loadCase = added(
        d, s::addItem(d, s::LoadCase{.id = {}, .name = "live", .standard = {}, .category = {}}));
    added(d, s::addItem(d, s::LoadItem{.id = {},
                                       .loadCase = loadCase,
                                       .targets = on({id}),
                                       .action = s::FaceLoad{.kind = c::FaceLoad::Kind::Pressure,
                                                             .value = Vec3(3, 0, 0)}}));
    added(d, s::addItem(d, s::LoadItem{.id = {},
                                       .loadCase = loadCase,
                                       .targets = edge,
                                       .action = s::ShellEdgeLoad{.axes = c::ShellEdgeAxes::Local,
                                                                  .force = Vec3(1, 2, 0),
                                                                  .moment = 5.0}}));

    // Before MESH: the support on its edge, the ends among its places.
    const auto before = fem::app::buildSymbols(d, drawing, {}, {}).supports;
    REQUIRE(before.size() >= 2);
    CHECK(before.front().at.isApprox(Vec3(0, 0, 1), 1e-9));
    CHECK(before.back().at.isApprox(Vec3(2, 0, 1), 1e-9));

    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = 0.5;
    auto meshed = fem::mesher::meshDrawing(drawing, options);
    REQUIRE(meshed.has_value());
    s::MeshContext context;
    context.mesh = std::make_shared<const c::Mesh>(std::move(meshed->mesh));
    context.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(meshed->map));
    context.generation = 1;
    context.drawingRevision = drawing.revision();
    fem::app::SymbolOptions symbols;
    symbols.shellAxesOf = shell;
    const auto set = fem::app::buildSymbols(d, drawing, context, symbols);
    CHECK(set.supports.size() == 5); // the nodes of the top
    CHECK(set.axes.size() == 1);
    REQUIRE(set.axes.size() == 1);
    // The pressure against the normal drawn.
    REQUIRE(set.forces.size() == 8);
    for (const auto& f : set.forces) {
        CHECK(f.vector.isApprox(-3.0 * set.axes.front().axes.col(2), 1e-9));
    }
    // Along the whole edge: outward is up, the local y and the moment along
    // the curve of the edge, whatever way the elements run.
    CHECK(std::abs(lengthOf(set) - 2.0) <= 1e-9);
    for (const auto& l : set.distributed) {
        CHECK(l.startValue.isApprox(Vec3(2.0 * way, 0, 1), 1e-9));
    }
    REQUIRE_FALSE(set.moments.empty());
    for (const auto& m : set.moments) {
        CHECK(m.axis.isApprox(Vec3(5.0 * way, 0, 0), 1e-9));
    }
}
