#include "frame_document.hpp"

#include <fem/core/element_integration.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/io/gmsh_reader.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// Feature 028, T10 (design §6, §8): REQ-028-10, 12, 13. The quadratic
// elements of imported .msh files (every type the analysis accepts) and of a
// MESH in the drawing's order, built with the integration of the
// assignments; bars on mid-edge nodes. Feature 029 (REQ-029-12): the
// Pyramid14 too.

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using c::ElementType;
using fem::geom::Drawing;
using fem::geom::EntityId;
using fem::geom::Vec3;
using fem::setup::test::added;
using fem::setup::test::entities;

// A .msh 4.1 ASCII file of one element of `type` (id 1, nodes 1 to n at
// Gmsh's reference coordinates, so its jacobian is positive) in the
// physical group "body" of its dimension. With `barFrom`, also a Line2
// (id 2) from that node to a new node n + 1 at `barTo`, in the physical
// group "bar" (dimension 1).
std::string mshOf(ElementType type, std::optional<int> barFrom = std::nullopt,
                  const Vec3& barTo = Vec3::Zero())
{
    const c::ElementTypeInfo& info = c::elementTypeInfo(type);
    const auto reference = c::referenceNodeCoordinates(type);
    const int d = info.dimension;
    const auto n = static_cast<int>(reference.size());
    const bool bar = barFrom.has_value();
    std::ostringstream out;
    out << "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n";
    out << "$PhysicalNames\n" << (bar ? 2 : 1) << "\n" << d << " 1 \"body\"\n";
    if (bar) {
        out << "1 2 \"bar\"\n";
    }
    out << "$EndPhysicalNames\n";
    // Entities: the curve of the bar, the surface or volume of the element.
    out << "$Entities\n0 " << (bar ? 1 : 0) << " " << (d == 2 ? 1 : 0) << " " << (d == 3 ? 1 : 0)
        << "\n";
    if (bar) {
        out << "1 -5 -5 -5 5 5 5 1 2 0\n";
    }
    out << "1 -5 -5 -5 5 5 5 1 1 0\n";
    out << "$EndEntities\n";
    const int nodes = n + (bar ? 1 : 0);
    out << "$Nodes\n1 " << nodes << " 1 " << nodes << "\n" << d << " 1 0 " << nodes << "\n";
    for (int k = 1; k <= nodes; ++k) {
        out << k << "\n";
    }
    for (const auto& p : reference) {
        out << p[0] << " " << p[1] << " " << p[2] << "\n";
    }
    if (bar) {
        out << barTo.x() << " " << barTo.y() << " " << barTo.z() << "\n";
    }
    out << "$EndNodes\n";
    out << "$Elements\n" << (bar ? 2 : 1) << " " << (bar ? 2 : 1) << " 1 " << (bar ? 2 : 1) << "\n";
    out << d << " 1 " << info.gmshType << " 1\n1";
    for (int k = 1; k <= n; ++k) {
        out << " " << k;
    }
    out << "\n";
    if (bar) {
        out << "1 1 1 1\n2 " << *barFrom << " " << nodes << "\n";
    }
    out << "$EndElements\n";
    return out.str();
}

s::MeshContext imported(const std::string& msh)
{
    auto read = fem::io::readGmsh(msh, "quadratic.msh");
    REQUIRE(read.has_value());
    CHECK(read->warnings.empty());
    s::MeshContext mesh;
    mesh.mesh = std::make_shared<const c::Mesh>(std::move(read->mesh));
    mesh.generation = 7; // imported: no map, no drawing revision
    return mesh;
}

// The index of the element of id `id` (the mesh orders them by type).
c::ElementIndex indexOf(const c::Mesh& mesh, c::ExternalId id)
{
    const auto index = mesh.findElement(id);
    REQUIRE(index.has_value());
    return index.value_or(0);
}

s::Targets group(const std::string& name, int dimension)
{
    s::Targets t;
    t.groups.push_back({.name = name, .dimension = dimension});
    return t;
}

bool errorFree(const std::vector<s::BuildIssue>& issues)
{
    for (const s::BuildIssue& i : issues) {
        if (i.severity == s::Severity::Error) {
            UNSCOPED_INFO("error " << static_cast<int>(i.kind) << ": " << i.detail);
        }
    }
    return std::ranges::none_of(
        issues, [](const s::BuildIssue& i) { return i.severity == s::Severity::Error; });
}

// Steel, the element of the "body" group made of it with `integration`, a
// load case with a force at the nodes of largest x, the nodes of smallest x
// held (and the far end of the bar, with a bar).
struct Model
{
    s::MeshContext mesh;
    Drawing drawing;
    s::Document document;
    s::ItemId loadCase{};

    Model(s::MeshContext meshContext, c::Integration integration, bool bar)
        : mesh(std::move(meshContext))
    {
        const c::Mesh& m = *mesh.mesh;
        const c::ElementIndex body = indexOf(m, 1);
        const bool plane = c::elementTypeInfo(m.elementType(body)).dimension == 2;
        added(document, s::addItem(document, s::MaterialItem{.id = {},
                                                             .data = {.name = "steel",
                                                                      .youngsModulus = 2.0e8,
                                                                      .poissonsRatio = 0.3},
                                                             .standard = {},
                                                             .grade = {},
                                                             .properties = {}}));
        if (plane) {
            added(document, s::assign(document, s::PlaneAssignmentItem{
                                                    .id = {},
                                                    .targets = group("body", 2),
                                                    .data = {.elements = {},
                                                             .state = {},
                                                             .material = "steel",
                                                             .thickness = 0.1,
                                                             .quad = {},
                                                             .integration = integration}}));
        } else {
            added(document, s::assign(document, s::SolidAssignmentItem{
                                                    .id = {},
                                                    .targets = group("body", 3),
                                                    .data = {.elements = {},
                                                             .material = "steel",
                                                             .hex = {},
                                                             .integration = integration}}));
        }
        if (bar) {
            added(document,
                  s::addItem(document,
                             s::SectionItem{.id = {},
                                            .data = {.name = "R",
                                                     .shape = c::Rectangle{.b = 0.1, .h = 0.1}}}));
            added(document,
                  s::assign(document,
                            s::BarAssignment{.id = {},
                                             .targets = group("bar", 1),
                                             .data = {.elements = {},
                                                      .kind = plane ? c::ElementKind::Truss2D
                                                                    : c::ElementKind::Truss3D,
                                                      .material = "steel",
                                                      .section = "R"}}));
        }
        loadCase =
            added(document,
                  s::addItem(document,
                             s::LoadCase{.id = {}, .name = "G", .standard = {}, .category = {}}));
        // The nodes of the element at its smallest and largest x.
        const auto element = m.elementNodes(body);
        double low = 1e9;
        double high = -1e9;
        for (const c::NodeIndex node : element) {
            low = std::min(low, m.nodeCoordinates(node).x());
            high = std::max(high, m.nodeCoordinates(node).x());
        }
        s::SupportItem support{.id = {}, .targets = {}, .held = {}};
        s::Targets loaded;
        for (const c::NodeIndex node : element) {
            if (m.nodeCoordinates(node).x() == low) {
                support.targets.nodes.push_back(m.nodeId(node));
            } else if (m.nodeCoordinates(node).x() == high) {
                loaded.nodes.push_back(m.nodeId(node));
            }
        }
        if (bar) {
            support.targets.nodes.push_back(m.nodeId(m.nodeCount() - 1));
        }
        support.targets.meshGeneration = mesh.generation;
        loaded.meshGeneration = mesh.generation;
        support.held.at(0) = support.held.at(1) = true;
        support.held.at(2) = !plane;
        added(document, s::assign(document, support));
        added(document,
              s::addItem(document,
                         s::LoadItem{.id = {},
                                     .loadCase = loadCase,
                                     .targets = loaded,
                                     .action = c::NodalForce{
                                         .nodes = {}, .force = Eigen::Vector3d(1.0, 0.5, 0.0)}}));
    }

    [[nodiscard]] s::BuildResult build() const
    {
        return s::buildModel(document, drawing, mesh, {.item = loadCase});
    }
    [[nodiscard]] std::vector<s::BuildIssue> check() const
    {
        return s::checkModel(document, drawing, mesh, {.item = loadCase});
    }
};

std::set<c::ExternalId> idsOf(const c::ElementTarget& target)
{
    REQUIRE(std::holds_alternative<c::ElementIds>(target));
    const auto& ids = std::get<c::ElementIds>(target).ids;
    return {ids.begin(), ids.end()};
}

} // namespace

// AC-3: REQ-028-10, 13 — a .msh with one element of each quadratic type the
// analysis accepts; io reads it, setup builds a valid model whose 2D or 3D
// assignment has the integration of the item.
TEST_CASE("REQ-028-10: imported quadratic elements build a valid model with the integration",
          "[setup][quadratic]")
{
    const ElementType type =
        GENERATE(ElementType::Tri6, ElementType::Quad8, ElementType::Quad9, ElementType::Tet10,
                 ElementType::Hex20, ElementType::Hex27, ElementType::Wedge15, ElementType::Wedge18,
                 ElementType::Pyramid13, ElementType::Pyramid14);
    const c::Integration integration = GENERATE(c::Integration::Full, c::Integration::Reduced);
    const c::ElementTypeInfo& info = c::elementTypeInfo(type);
    INFO(info.name << (integration == c::Integration::Reduced ? " reduced" : " full"));

    const Model model(imported(mshOf(type)), integration, false);
    const c::Mesh& mesh = *model.mesh.mesh;
    REQUIRE(mesh.elementCount() == 1);
    CHECK(mesh.elementType(0) == type);
    CHECK(mesh.nodeCount() == info.nodeCount);

    const s::BuildResult built = model.build();
    CHECK(errorFree(built.issues));
    if (info.dimension == 2) {
        REQUIRE(built.model.planeAssignments.size() == 1);
        CHECK(built.model.solidAssignments.empty());
        const c::PlaneAssignment& a = built.model.planeAssignments.front();
        CHECK(idsOf(a.elements) == std::set<c::ExternalId>{1});
        CHECK(a.integration == integration);
    } else {
        REQUIRE(built.model.solidAssignments.size() == 1);
        CHECK(built.model.planeAssignments.empty());
        const c::SolidAssignment& a = built.model.solidAssignments.front();
        CHECK(idsOf(a.elements) == std::set<c::ExternalId>{1});
        CHECK(a.integration == integration);
    }
    CHECK(built.model.inactive.ids.empty());
    // Reduced on a type without it (Tri6, Tet10, Pyramid13, Pyramid14) is no error:
    // the core takes the full rule.
    CHECK(errorFree(model.check()));
}

// REQ-028-12: a bar on a mid-edge node of a quadratic element is a bar like
// any other; the node is a node as another.
TEST_CASE("REQ-028-12: a truss on a mid-edge node of a Quad8 and of a Tet10 builds and validates",
          "[setup][quadratic]")
{
    // Quad8: local node 4 is the middle of the side (0, 1), at (0, -1).
    // Tet10: local node 4 is the middle of the edge (0, 1), at (0.5, 0, 0).
    const bool plane = GENERATE(true, false);
    const ElementType type = plane ? ElementType::Quad8 : ElementType::Tet10;
    const Vec3 mid = plane ? Vec3(0, -1, 0) : Vec3(0.5, 0, 0);
    INFO(c::elementTypeInfo(type).name);

    const Model model(imported(mshOf(type, 5, mid - Vec3(0, 1, 0))), c::Integration::Full, true);
    const c::Mesh& mesh = *model.mesh.mesh;
    REQUIRE(mesh.elementCount() == 2);
    const auto quadratic = mesh.elementNodes(indexOf(mesh, 1));
    const auto line = mesh.elementNodes(indexOf(mesh, 2));
    CHECK(mesh.elementType(indexOf(mesh, 1)) == type);
    CHECK(mesh.elementType(indexOf(mesh, 2)) == ElementType::Line2);
    // The bar starts at the element's mid node.
    CHECK(line[0] == quadratic[4]);
    CHECK((mesh.nodeCoordinates(line[0]) - mid).norm() < 1e-12);

    const s::BuildResult built = model.build();
    CHECK(errorFree(built.issues));
    REQUIRE(built.model.assignments.size() == 1);
    CHECK(idsOf(built.model.assignments.front().elements) == std::set<c::ExternalId>{2});
    CHECK(built.model.assignments.front().kind ==
          (plane ? c::ElementKind::Truss2D : c::ElementKind::Truss3D));
    CHECK(built.model.planeAssignments.size() == (plane ? 1U : 0U));
    CHECK(built.model.solidAssignments.size() == (plane ? 0U : 1U));
    CHECK(built.model.inactive.ids.empty());
    CHECK(errorFree(model.check()));
}

// REQ-028-13: a MESH in the drawing's order (Quadratic) gives Quad8 in the
// region; its assignment carries the integration, and a support on a region
// edge holds the mid nodes of the edge as well (REQ-028-16).
TEST_CASE("REQ-028-13: a region meshed in the drawing's quadratic order builds with its mid nodes",
          "[setup][quadratic]")
{
    Drawing drawing;
    fem::geom::RegionEntity region;
    const std::vector<Vec3> p{Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0), Vec3(0, 2, 0)};
    fem::geom::RegionLoop loop;
    for (std::size_t k = 0; k < p.size(); ++k) {
        loop.push_back({.shape = fem::geom::LineEntity{.start = p[k], .end = p[(k + 1) % 4]},
                        .reversed = false});
    }
    region.loops.push_back(std::move(loop));
    region.mesh.method = fem::geom::RegionMethod::Structured;
    region.mesh.element = fem::geom::RegionElement::Quad;
    const EntityId id = drawing.nextId();
    fem::geom::DrawingEdit edit;
    edit.added.push_back(fem::geom::Entity{.id = id, .shape = std::move(region)});
    drawing.apply(edit);
    drawing.setMeshSettings({.order = fem::geom::ElementOrder::Quadratic});

    // As the app's MESH does: the options take the drawing's order.
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = 1.0;
    options.order = drawing.meshSettings().order;
    auto meshed = fem::mesher::meshDrawing(drawing, options);
    REQUIRE(meshed.has_value());
    s::MeshContext mesh;
    mesh.mesh = std::make_shared<const c::Mesh>(std::move(meshed->mesh));
    mesh.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(meshed->map));
    mesh.generation = 1;
    mesh.drawingRevision = drawing.revision();
    const c::Mesh& m = *mesh.mesh;
    REQUIRE(m.elementCount() == 8);
    for (int e = 0; e < m.elementCount(); ++e) {
        CHECK(m.elementType(e) == ElementType::Quad8);
    }

    s::Document document;
    added(document, s::addItem(document, s::MaterialItem{.id = {},
                                                         .data = {.name = "steel",
                                                                  .youngsModulus = 2.0e8,
                                                                  .poissonsRatio = 0.3},
                                                         .standard = {},
                                                         .grade = {},
                                                         .properties = {}}));
    added(document, s::assign(document, s::PlaneAssignmentItem{
                                            .id = {},
                                            .targets = entities({id}),
                                            .data = {.elements = {},
                                                     .state = {},
                                                     .material = "steel",
                                                     .thickness = 0.1,
                                                     .quad = {},
                                                     .integration = c::Integration::Reduced}}));
    s::SupportItem support{.id = {}, .targets = {}, .held = {}};
    support.targets.regionEdges = {{.region = id, .loop = 0, .edge = 3}}; // x = 0
    support.held.at(0) = support.held.at(1) = true;
    added(document, s::assign(document, support));
    const s::ItemId loadCase = added(
        document,
        s::addItem(document, s::LoadCase{.id = {}, .name = "G", .standard = {}, .category = {}}));

    const s::BuildResult built = s::buildModel(document, drawing, mesh, {.item = loadCase});
    CHECK(errorFree(built.issues));
    REQUIRE(built.model.planeAssignments.size() == 1);
    const c::PlaneAssignment& a = built.model.planeAssignments.front();
    CHECK(idsOf(a.elements).size() == 8);
    CHECK(a.integration == c::Integration::Reduced);

    // The edge x = 0 of 2 segments: 3 corners and 2 mid nodes.
    std::set<c::ExternalId> held;
    for (const c::Restraint& r : built.model.restraints) {
        REQUIRE(std::holds_alternative<c::NodeIds>(r.nodes));
        for (const c::ExternalId node : std::get<c::NodeIds>(r.nodes).ids) {
            held.insert(node);
        }
    }
    REQUIRE(held.size() == 5);
    std::set<double> heights;
    for (const c::ExternalId node : held) {
        const auto index = m.findNode(node);
        REQUIRE(index.has_value());
        const Vec3 at = m.nodeCoordinates(index.value_or(0));
        CHECK(std::abs(at.x()) < 1e-12);
        heights.insert(std::round(at.y() * 2.0) / 2.0);
    }
    CHECK(heights == std::set<double>{0.0, 0.5, 1.0, 1.5, 2.0});
    CHECK(errorFree(s::checkModel(document, drawing, mesh, {.item = loadCase})));
}
