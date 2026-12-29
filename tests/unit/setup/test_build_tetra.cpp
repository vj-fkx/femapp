// Feature 037 (T08, REQ-037-10, NFR-037-06): solids of tetrahedra from the
// drawing to the result: the loads and supports of their faces, a constant
// stress kept exactly through the pyramids, and the thick sphere of Lame.

#include "frame_document.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/run_control.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <memory>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;
namespace g = fem::geom;
using g::EntityId;
using g::Vec3;
using s::test::added;

constexpr double kE = 1000.0;
constexpr double kNu = 0.3;

template <typename T>
T made(g::SolidResult<T> solid)
{
    REQUIRE(solid.has_value());
    return std::move(*solid);
}

g::SolidEntity box(const Vec3& corner, const Vec3& size)
{
    return made(g::makeBox(g::WorkPlane{}, corner, size, 1e-9));
}

struct Job
{
    g::Drawing drawing;
    s::Document document;
    s::ItemId loadCase{};
    s::MeshContext context;

    Job()
    {
        added(document, s::addItem(document, s::MaterialItem{.id = {},
                                                             .data = {.name = "steel",
                                                                      .youngsModulus = kE,
                                                                      .poissonsRatio = kNu},
                                                             .standard = {},
                                                             .grade = {},
                                                             .properties = {}}));
        loadCase =
            added(document,
                  s::addItem(document,
                             s::LoadCase{.id = {}, .name = "P", .standard = {}, .category = {}}));
    }

    EntityId add(g::SolidEntity solid, g::SolidMeshKind kind)
    {
        solid.mesh.kind = kind;
        const EntityId id = drawing.nextId();
        drawing.apply({.removed = {}, .added = {{.id = id, .shape = std::move(solid)}}});
        s::SolidAssignmentItem item{.id = {}, .targets = s::test::entities({id}), .data = {}};
        item.data.material = "steel";
        added(document, s::assign(document, std::move(item)));
        return id;
    }

    void mesh(double size, g::ElementOrder order)
    {
        fem::mesher::DrawingMeshOptions options;
        options.lines.defaults.length = size;
        options.order = order;
        auto result = fem::mesher::meshDrawing(drawing, options);
        REQUIRE(result.has_value());
        CHECK(result->report.sweeps.leftOut.empty());
        context.mesh = std::make_shared<const c::Mesh>(std::move(result->mesh));
        context.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(result->map));
        ++context.generation;
        context.drawingRevision = drawing.revision();
    }

    // The faces, of any solid, with all their nodes where `on` holds.
    [[nodiscard]] s::Targets faces(const std::function<bool(const Vec3&)>& on) const
    {
        s::Targets targets;
        for (const auto& face : context.map->solidFaces) {
            const bool all = std::ranges::all_of(face.faces, [&](const c::FaceRef& f) {
                const auto nodes = context.mesh->elementNodes(f.element);
                const auto locals = c::localFaceNodes(context.mesh->elementType(f.element), f.face);
                return std::ranges::all_of(locals, [&](auto k) {
                    return on(context.mesh->nodeCoordinates(nodes[static_cast<std::size_t>(k)]));
                });
            });
            if (all && !face.faces.empty()) {
                targets.solidFaces.push_back({.solid = face.solid, .face = face.face});
            }
        }
        REQUIRE_FALSE(targets.solidFaces.empty());
        return targets;
    }

    void hold(s::Targets targets, std::size_t dof)
    {
        s::SupportItem item{.id = {}, .targets = std::move(targets), .held = {}};
        item.held.at(dof) = true;
        added(document, s::assign(document, std::move(item)));
    }

    // Held at the planes x = 0, y = 0 and z = 0, each along its normal.
    void holdPlanes()
    {
        for (int axis = 0; axis < 3; ++axis) {
            hold(faces([axis](const Vec3& p) { return std::abs(p[axis]) < 1e-9; }),
                 static_cast<std::size_t>(axis));
        }
    }

    void press(s::Targets targets, double pressure)
    {
        added(document,
              s::addItem(document,
                         s::LoadItem{.id = {},
                                     .loadCase = loadCase,
                                     .targets = std::move(targets),
                                     .action = s::FaceLoad{.kind = c::FaceLoad::Kind::Pressure,
                                                           .value = Vec3(pressure, 0, 0)}}));
    }

    c::StaticResult solve()
    {
        s::CaseOutcome outcome = s::runCase(document, drawing, context, loadCase, c::RunControl{});
        for (const s::BuildIssue& issue : outcome.issues) {
            UNSCOPED_INFO("issue " << static_cast<int>(issue.kind) << ' ' << issue.detail);
        }
        CHECK(outcome.issues.empty());
        REQUIRE(outcome.result.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): required above.
        return std::get<c::StaticResult>(std::move(outcome.result->data));
    }
};

} // namespace

TEST_CASE("REQ-037-10: a constant stress goes through tetrahedra and pyramids exactly",
          "[setup][tetra]")
{
    const g::ElementOrder order = GENERATE(g::ElementOrder::Linear, g::ElementOrder::Quadratic);
    Job job;
    job.add(box(Vec3(0, 0, 0), Vec3(1, 1, 1)), g::SolidMeshKind::Sweep);
    job.add(box(Vec3(0, 0, 1), Vec3(1, 1, 1)), g::SolidMeshKind::Tetrahedra);
    job.mesh(0.34, order);
    const c::Mesh& mesh = *job.context.mesh;
    const bool linear = order == g::ElementOrder::Linear;
    CHECK(mesh.elementCount(linear ? c::ElementType::Hex8 : c::ElementType::Hex20) > 0);
    CHECK(mesh.elementCount(linear ? c::ElementType::Pyramid5 : c::ElementType::Pyramid13) > 0);
    CHECK(mesh.elementCount(linear ? c::ElementType::Tet4 : c::ElementType::Tet10) > 0);
    job.holdPlanes();
    constexpr double kPressure = 2.0;
    job.press(job.faces([](const Vec3& p) { return std::abs(p.z() - 2.0) < 1e-9; }), kPressure);
    const c::StaticResult result = job.solve();
    double worst = 0.0;
    for (c::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        const Vec3 p = mesh.nodeCoordinates(n);
        const Vec3 exact = kPressure / kE * Vec3(kNu * p.x(), kNu * p.y(), -p.z());
        worst = std::max(worst, (result.displacements[static_cast<std::size_t>(n)] - exact).norm());
    }
    CHECK(worst <= 1e-9 * 2.0 * kPressure / kE);
}

TEST_CASE("NFR-037-06: the thick sphere of Lame in tetrahedra", "[setup][tetra][benchmark]")
{
    constexpr double kInner = 1.0;
    constexpr double kOuter = 2.0;
    constexpr double kPressure = 1.0;
    const auto errorOf = [&](double size, g::ElementOrder order) {
        const auto ball = [](double radius) {
            return made(g::makeSphere(g::WorkPlane{}, Vec3::Zero(), radius, 1e-9));
        };
        const std::vector<g::SolidEntity> outer{ball(kOuter)};
        const std::vector<g::SolidEntity> inner{ball(kInner)};
        const auto hollow = made(g::solidBoolean(g::RegionBoolean::Subtract, outer, inner, 1e-9));
        const std::vector<g::SolidEntity> corner{box(Vec3::Zero(), Vec3(3, 3, 3))};
        const auto octant =
            made(g::solidBoolean(g::RegionBoolean::Intersect, hollow, corner, 1e-9));
        REQUIRE(octant.size() == 1);
        Job job;
        job.add(octant.front(), g::SolidMeshKind::Tetrahedra);
        job.mesh(size, order);
        job.holdPlanes();
        job.press(job.faces([](const Vec3& p) { return p.norm() < 1.2; }), kPressure);
        const c::StaticResult result = job.solve();
        const double cube = kInner * kInner * kInner;
        const double outerCube = kOuter * kOuter * kOuter;
        const double scale = kPressure * cube / (kE * (outerCube - cube));
        double error = 0.0;
        double exactSum = 0.0;
        const c::Mesh& mesh = *job.context.mesh;
        for (c::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
            const Vec3 p = mesh.nodeCoordinates(n);
            const double r = p.norm();
            const double exact =
                scale * (((1.0 - (2.0 * kNu)) * r) + ((1.0 + kNu) * outerCube / (2.0 * r * r)));
            const Vec3 u = exact / r * p;
            error += (result.displacements[static_cast<std::size_t>(n)] - u).squaredNorm();
            exactSum += u.squaredNorm();
        }
        const double relative = std::sqrt(error / exactSum);
        WARN("NFR-037-06 thick sphere, size " << size << ", " << mesh.elementCount()
                                              << " elements: displacement error "
                                              << 100.0 * relative << "%");
        return relative;
    };
    const double coarse = errorOf(0.4, g::ElementOrder::Linear);
    const double fine = errorOf(0.2, g::ElementOrder::Linear);
    CHECK(fine < 0.45 * coarse);
    CHECK(fine < 0.03);
    CHECK(errorOf(0.4, g::ElementOrder::Quadratic) < 0.005);
}
