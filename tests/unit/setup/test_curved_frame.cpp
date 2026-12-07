// 016 T30 (AC-7, REQ-016-34): a half circle arch drawn as an arc, meshed
// with Line3, prepared through the document of 010 and solved: the same
// thrust, crown moment and crown deflection as the reference of the
// "two-hinged half circle arch" of 008b.

#include "arc_reference.hpp"
#include "beam_models.hpp"
#include "frame_document.hpp"

#include <fem/core/static_analysis.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <optional>
#include <utility>

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::core::test::ArcReference;
using fem::core::test::Internal;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::Vec3;
using fem::setup::test::added;
using fem::setup::test::addPoint;
using fem::setup::test::entities;

constexpr double kTolerance = 1e-8; // NFR-008b-01, as the test of 008b

// The generic section of the tests of 008b, for the reference.
fem::core::test::ArcSection genericArcSection()
{
    using namespace fem::core::test;
    return {.ea = kE * kArea,
            .gay = kG * kShearArea,
            .gaz = kG * kShearArea,
            .gj = kG * kJ,
            .eiy = kE * kIy,
            .eiz = kE * kIz};
}

// The internal node at p.
c::NodeIndex nodeAt(const c::Mesh& mesh, const Vec3& p)
{
    std::optional<c::NodeIndex> found;
    for (c::NodeIndex n = 0; n < mesh.nodeCount() && !found; ++n) {
        if ((mesh.nodeCoordinates(n) - p).norm() < 1e-9) {
            found = n;
        }
    }
    REQUIRE(found.has_value());
    return found.value_or(0);
}

} // namespace

TEST_CASE("a half circle arch drawn, meshed and solved", "[setup][curved][verification]")
{
    const double r = 5.0;
    const double pi = std::numbers::pi;
    const Eigen::Vector3d q(0.0, -4e3, 0.0);

    // The reference of 008b: the determinate base (hinge at theta = 0,
    // vertical roller at pi), the thrust by the force method, and a unit
    // vertical force at the crown for the deflection.
    const ArcReference reference{.r = r, .section = genericArcSection(), .planar = true};
    const auto rule = fem::core::test::gaussLegendre(64);
    double loadMoment = 0.0;
    for (const auto& [x, w] : rule) {
        const double theta = pi / 2 + pi / 2 * x;
        loadMoment += w * (reference.point(theta) - reference.point(0.0)).cross(q).z() * r * pi / 2;
    }
    const Eigen::Vector3d a = reference.point(0.0);
    const Eigen::Vector3d b = reference.point(pi);
    const double roller = -loadMoment / (b - a).x();
    const auto base = [&](double theta) {
        return Internal(reference.fromUniform(theta, pi, q) +
                        reference.fromPoint(theta, pi, Eigen::Vector3d(0.0, roller, 0.0),
                                            Eigen::Vector3d::Zero()));
    };
    const auto thrust = [&](double theta) {
        return reference.fromPoint(theta, pi, Eigen::Vector3d::UnitX(), Eigen::Vector3d::Zero());
    };
    const double h =
        -reference.work(0.0, pi, base, thrust) / reference.work(0.0, pi, thrust, thrust);
    const auto total = [&](double theta) { return Internal(base(theta) + h * thrust(theta)); };
    const double crownRoller = -(reference.point(pi / 2) - a).x() / (b - a).x();
    const auto crown = [&](double theta) {
        Internal x = reference.fromPoint(theta, pi, Eigen::Vector3d(0.0, crownRoller, 0.0),
                                         Eigen::Vector3d::Zero());
        if (theta < pi / 2) {
            x += reference.fromPoint(theta, pi / 2, Eigen::Vector3d::UnitY(),
                                     Eigen::Vector3d::Zero());
        }
        return x;
    };
    const double deflection =
        reference.work(0.0, pi / 2, total, crown) + reference.work(pi / 2, pi, total, crown);
    const double crownMoment = total(pi / 2)[5];

    // Drawn: the arc and a point at each end for the hinges.
    Drawing drawing;
    const EntityId arch = drawing.nextId();
    {
        DrawingEdit edit;
        edit.added.push_back(
            Entity{.id = arch,
                   .shape = fem::geom::ArcEntity{
                       .center = Vec3::Zero(), .radius = r, .startAngle = 0.0, .endAngle = pi}});
        drawing.apply(edit);
    }
    const EntityId left = addPoint(drawing, Vec3(-r, 0.0, 0.0));
    const EntityId right = addPoint(drawing, Vec3(r, 0.0, 0.0));

    // Meshed with Line3, an even number of elements (a node at the crown).
    const int divisions = GENERATE(2, 8);
    CAPTURE(divisions);
    fem::mesher::LineMeshOptions options;
    options.defaults.divisions = divisions;
    options.defaults.quadratic = true;
    auto meshed = fem::mesher::meshLines(drawing, options);
    REQUIRE(meshed.has_value());
    s::MeshContext context;
    context.mesh = std::make_shared<const c::Mesh>(std::move(meshed->mesh));
    context.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(meshed->map));
    context.generation = 1;
    context.drawingRevision = drawing.revision();

    // Prepared through the document: steel, the section of 008b, the arch
    // as a Timoshenko 2D beam with the exact arc, the hinges, the load.
    s::Document d;
    added(d, s::addItem(d, s::MaterialItem{.id = {},
                                           .data = fem::core::test::steel(),
                                           .standard = {},
                                           .grade = {},
                                           .properties = {}}));
    added(d, s::addItem(d, s::SectionItem{.id = {}, .data = fem::core::test::genericSection()}));
    added(d, s::assign(d, s::BarAssignment{.id = {},
                                           .targets = entities({arch}),
                                           .data = {.elements = {},
                                                    .kind = c::ElementKind::Beam2D,
                                                    .material = "Steel",
                                                    .section = "S",
                                                    .theory = c::BeamTheory::Timoshenko,
                                                    .curved = c::CurvedFormulation::Arc}}));
    s::SupportItem hinges{.id = {}, .targets = entities({left, right}), .held = {}};
    hinges.held[static_cast<std::size_t>(c::DofType::U)] = true;
    hinges.held[static_cast<std::size_t>(c::DofType::V)] = true;
    added(d, s::assign(d, hinges));
    const s::ItemId loadCase = added(
        d, s::addItem(d, s::LoadCase{.id = {}, .name = "uniform", .standard = {}, .category = {}}));
    added(d, s::addItem(d, s::LoadItem{.id = {},
                                       .loadCase = loadCase,
                                       .targets = entities({arch}),
                                       .action = c::DistributedLoad{.elements = {},
                                                                    .axes = c::Axes::Global,
                                                                    .startValue = q,
                                                                    .endValue = q}}));

    const s::BuildResult built = s::buildModel(d, drawing, context, {.item = loadCase});
    for (const s::BuildIssue& issue : built.issues) {
        INFO(static_cast<int>(issue.kind) << " " << issue.detail);
        CHECK(issue.severity != s::Severity::Error);
    }
    const c::StaticResult result = fem::core::test::solve(built.model);
    const c::Mesh& mesh = *result.mesh;

    // The thrust at the support at pi, the deflection of the crown.
    const auto atPi = static_cast<std::size_t>(nodeAt(mesh, Vec3(-r, 0.0, 0.0)));
    const auto top = nodeAt(mesh, Vec3(0.0, r, 0.0));
    CHECK(fem::core::test::near(result.reactions[atPi].x(), h, kTolerance));
    CHECK(fem::core::test::near(result.displacements[static_cast<std::size_t>(top)].y(), deflection,
                                kTolerance));
    // The moment at the crown, at the end of the element that reaches it
    // and the start of the next.
    int found = 0;
    for (c::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const auto nodes = mesh.elementNodes(e);
        const std::optional<c::BeamResult>& beam = result.beams[static_cast<std::size_t>(e)];
        if (nodes.size() != 3 || !beam) {
            continue;
        }
        if (nodes[1] == top) {
            CHECK(fem::core::test::near(beam->end().mz, crownMoment, kTolerance, h * r));
            ++found;
        }
        if (nodes[0] == top) {
            CHECK(fem::core::test::near(beam->start().mz, crownMoment, kTolerance, h * r));
            ++found;
        }
    }
    CHECK(found == 2);
}
