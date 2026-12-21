#include "frame_document.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/run_control.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <memory>
#include <numbers>
#include <utility>
#include <variant>
#include <vector>

// Feature 026, T19 (NFR-026-04; REQ-026-13, 20 to 22): the whole path. Solids
// drawn, meshed, given a material, supports and loads by their faces, and
// calculated, against known solutions.

namespace {

namespace s = fem::setup;
namespace c = fem::core;
namespace g = fem::geom;
using fem::geom::EntityId;
using fem::geom::Vec3;
using fem::setup::test::added;

constexpr double kE = 1000.0;
constexpr double kNu = 0.3;

// The distance from p to the triangle, exact when p falls inside it, else to
// its nearest corner: enough for points well inside a face.
double distanceTo(const Vec3& p, const std::array<Vec3, 3>& v)
{
    const Vec3 u = v[1] - v[0];
    const Vec3 w = v[2] - v[0];
    const Vec3 n = u.cross(w);
    const double area = n.squaredNorm();
    if (area > 0.0) {
        const Vec3 d = p - v[0];
        const double a = d.cross(w).dot(n) / area;
        const double b = u.cross(d).dot(n) / area;
        if (a >= 0.0 && b >= 0.0 && a + b <= 1.0) {
            return std::abs(d.dot(n)) / std::sqrt(area);
        }
    }
    return std::min({(p - v[0]).norm(), (p - v[1]).norm(), (p - v[2]).norm()});
}

// The face of the solid that a point is on.
int faceAt(const g::SolidEntity& solid, const Vec3& p)
{
    const g::SolidMesh& mesh = g::solidMesh(solid);
    int best = -1;
    double least = std::numeric_limits<double>::max();
    for (std::size_t f = 0; f < mesh.faceStart.size(); ++f) {
        const std::size_t end =
            f + 1 < mesh.faceStart.size() ? mesh.faceStart[f + 1] : mesh.indices.size();
        for (std::size_t i = mesh.faceStart[f]; i + 2 < end; i += 3) {
            const double d =
                distanceTo(p, {mesh.positions[mesh.indices[i]], mesh.positions[mesh.indices[i + 1]],
                               mesh.positions[mesh.indices[i + 2]]});
            if (d < least) {
                least = d;
                best = static_cast<int>(f);
            }
        }
    }
    REQUIRE(best >= 0);
    REQUIRE(least < 0.01);
    return best;
}

// Solids drawn and prepared by their faces.
struct Job
{
    g::Drawing drawing;
    s::Document document;
    s::MeshContext mesh;
    s::ItemId loadCase{};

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

    EntityId draw(g::SolidEntity solid, double size)
    {
        solid.mesh.size = size;
        solid.mesh.method = g::RegionMethod::Structured;
        g::DrawingEdit edit;
        const EntityId id = drawing.nextId();
        edit.added.push_back({.id = id, .shape = std::move(solid)});
        drawing.apply(edit);
        return id;
    }

    [[nodiscard]] const g::SolidEntity& solid(EntityId id) const
    {
        return std::get<g::SolidEntity>(drawing.find(id)->shape);
    }

    void resize(EntityId id, double size)
    {
        g::DrawingEdit edit;
        edit.removed.push_back(*drawing.find(id));
        edit.added = edit.removed;
        std::get<g::SolidEntity>(edit.added.front().shape).mesh.size = size;
        drawing.apply(edit);
    }

    void material(std::vector<EntityId> solids)
    {
        s::SolidAssignmentItem item{.id = {},
                                    .targets = {},
                                    .data = {.elements = {},
                                             .material = "steel",
                                             .hex = c::HexFormulation::IncompatibleModes}};
        item.targets.entities = std::move(solids);
        added(document, s::assign(document, std::move(item)));
    }

    [[nodiscard]] s::Targets at(EntityId id, const Vec3& point) const
    {
        s::Targets t;
        t.solidFaces.push_back({.solid = id, .face = faceAt(solid(id), point)});
        return t;
    }

    void hold(EntityId id, const Vec3& point, std::initializer_list<std::size_t> dofs)
    {
        s::SupportItem item{.id = {}, .targets = at(id, point), .held = {}};
        for (const std::size_t d : dofs) {
            item.held.at(d) = true;
        }
        added(document, s::assign(document, std::move(item)));
    }

    void load(EntityId id, const Vec3& point, c::FaceLoad::Kind kind, const Vec3& value)
    {
        added(document, s::addItem(document, s::LoadItem{.id = {},
                                                         .loadCase = loadCase,
                                                         .targets = at(id, point),
                                                         .action = s::FaceLoad{.kind = kind,
                                                                               .value = value}}));
    }

    c::StaticResult solve()
    {
        auto meshed = fem::mesher::meshDrawing(drawing, {});
        REQUIRE(meshed.has_value());
        REQUIRE(meshed->map.solidsLeftOut.empty());
        mesh.mesh = std::make_shared<const c::Mesh>(std::move(meshed->mesh));
        mesh.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(meshed->map));
        ++mesh.generation;
        mesh.drawingRevision = drawing.revision();
        s::CaseOutcome outcome = s::runCase(document, drawing, mesh, loadCase, c::RunControl{});
        for (const s::BuildIssue& issue : outcome.issues) {
            UNSCOPED_INFO("issue " << static_cast<int>(issue.kind) << ' ' << issue.detail);
        }
        CHECK(outcome.issues.empty());
        REQUIRE(outcome.result.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): required above.
        return std::get<c::StaticResult>(std::move(outcome.result->data));
    }

    [[nodiscard]] bool allHexes() const
    {
        for (c::ElementIndex e = 0; e < mesh.mesh->elementCount(); ++e) {
            if (mesh.mesh->elementType(e) != c::ElementType::Hex8) {
                return false;
            }
        }
        return mesh.mesh->elementCount() > 0;
    }
};

// The quarter of the ring a <= r <= b in the plane xy, extruded along z.
g::SolidEntity quarterTube(double a, double b, double height)
{
    g::RegionEntity region;
    const double quarter = std::numbers::pi / 2.0;
    region.loops.push_back(
        {{.shape = g::LineEntity{.start = Vec3(a, 0, 0), .end = Vec3(b, 0, 0)}, .reversed = false},
         {.shape = g::ArcEntity{.radius = b, .startAngle = 0.0, .endAngle = quarter},
          .reversed = false},
         {.shape = g::LineEntity{.start = Vec3(0, b, 0), .end = Vec3(0, a, 0)}, .reversed = false},
         {.shape = g::ArcEntity{.radius = a, .startAngle = 0.0, .endAngle = quarter},
          .reversed = true}});
    auto made = g::extrude(region, Vec3(0, 0, height), 1e-9);
    REQUIRE(made.has_value());
    return *made;
}

double hoop(const c::SolidTensor& t, const Vec3& p)
{
    const double r = std::hypot(p.x(), p.y());
    const double x = p.x() / r;
    const double y = p.y() / r;
    return (y * y * t.xx) - (2.0 * x * y * t.xy) + (x * x * t.yy);
}

// The cantilever [0, 10] x [0, 1] x [0, 1] held at x = 0.
constexpr double kLength = 10.0;
constexpr double kLoad = 0.1; // the tip force, down

g::SolidEntity beam()
{
    auto made = g::makeBox({}, Vec3::Zero(), Vec3(kLength, 1, 1), 1e-9);
    REQUIRE(made.has_value());
    return *made;
}

// Timoshenko: P L^3 / 3 E I + P L / (k G A), k = 10 (1 + nu) / (12 + 11 nu).
double timoshenko()
{
    const double inertia = 1.0 / 12.0;
    const double shear = kE / (2.0 * (1.0 + kNu));
    const double k = 10.0 * (1.0 + kNu) / (12.0 + (11.0 * kNu));
    return (kLoad * std::pow(kLength, 3.0) / (3.0 * kE * inertia)) +
           (kLoad * kLength / (k * shear));
}

// The mean deflection, down, of the nodes at x = L.
double tipDeflection(const c::Mesh& mesh, const c::StaticResult& r)
{
    double sum = 0.0;
    int count = 0;
    for (c::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        if (std::abs(mesh.nodeCoordinates(n).x() - kLength) < 1e-9) {
            sum -= r.displacements[static_cast<std::size_t>(n)].z();
            ++count;
        }
    }
    REQUIRE(count > 0);
    return sum / count;
}

} // namespace

TEST_CASE("Lame's cylinder drawn, meshed and calculated", "[setup][sweep][benchmark]")
{
    // Plane strain, internal pressure p: sigma_t = A + B / r^2 with
    // A = p a^2 / (b^2 - a^2), B = A b^2; u_r = (1 + nu) / E
    // ((1 - 2 nu) A r + B / r).
    constexpr double kA = 1.0;
    constexpr double kB = 2.0;
    constexpr double kP = 10.0;
    constexpr double kHeight = 0.25;
    const double lameA = kP * kA * kA / ((kB * kB) - (kA * kA));
    const double lameB = lameA * kB * kB;
    const auto stress = [&](double r) { return lameA + (lameB / (r * r)); };
    const auto radial = [&](double r) {
        return (1.0 + kNu) / kE * (((1.0 - (2.0 * kNu)) * lameA * r) + (lameB / r));
    };

    Job job;
    const EntityId tube = job.draw(quarterTube(kA, kB, kHeight), 0.05);
    const double d = std::sqrt(0.5);
    const double h = kHeight / 2.0;
    job.material({tube});
    job.hold(tube, Vec3(1.5, 0, h), {1});                 // y = 0: v
    job.hold(tube, Vec3(0, 1.5, h), {0});                 // x = 0: u
    job.hold(tube, Vec3(1.5 * d, 1.5 * d, 0), {2});       // z = 0: w
    job.hold(tube, Vec3(1.5 * d, 1.5 * d, kHeight), {2}); // z = h: w
    job.load(tube, Vec3(kA * d, kA * d, h), c::FaceLoad::Kind::Pressure, Vec3(kP, 0, 0));
    const c::StaticResult result = job.solve();
    CHECK(job.allHexes());
    const c::Mesh& mesh = *job.mesh.mesh;

    double worstU = 0.0;
    int onRadii = 0;
    for (c::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        const Vec3 p = mesh.nodeCoordinates(n);
        const double r = std::hypot(p.x(), p.y());
        if (std::abs(r - kA) < 1e-6 || std::abs(r - kB) < 1e-6) {
            const Vec3& u = result.displacements[static_cast<std::size_t>(n)];
            const double ur = ((u.x() * p.x()) + (u.y() * p.y())) / r;
            worstU = std::max(worstU, std::abs(ur - radial(r)) / radial(r));
            ++onRadii;
        }
    }
    CHECK(onRadii > 60);

    // The hoop stress at the centre of every element, the first and the last
    // layer included; and averaged at the nodes of both radii.
    double worstCentre = 0.0;
    std::vector<double> sum(static_cast<std::size_t>(mesh.nodeCount()), 0.0);
    std::vector<int> uses(sum.size(), 0);
    for (c::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const c::SolidResult& solid = result.solids[static_cast<std::size_t>(e)];
        REQUIRE(solid.corners == 8);
        Vec3 centre = Vec3::Zero();
        const auto nodes = mesh.elementNodes(e);
        for (std::size_t k = 0; k < 8; ++k) {
            const Vec3 p = mesh.nodeCoordinates(nodes[k]);
            centre += p / 8.0;
            sum[static_cast<std::size_t>(nodes[k])] += hoop(solid.stress.at(k), p);
            ++uses[static_cast<std::size_t>(nodes[k])];
        }
        const double exact = stress(std::hypot(centre.x(), centre.y()));
        worstCentre =
            std::max(worstCentre, std::abs(hoop(solid.centroidStress, centre) - exact) / exact);
    }
    double worstNode = 0.0;
    for (c::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        const Vec3 p = mesh.nodeCoordinates(n);
        const double r = std::hypot(p.x(), p.y());
        const auto k = static_cast<std::size_t>(n);
        if (std::abs(r - kA) < 1e-6 || std::abs(r - kB) < 1e-6) {
            worstNode = std::max(worstNode, std::abs((sum[k] / uses[k]) - stress(r)) / stress(r));
        }
    }
    WARN("NFR-026-04: Lame, " << mesh.elementCount() << " Hex8: u_r " << worstU
                              << ", hoop stress at the centres " << worstCentre
                              << ", at the nodes of r = a, b " << worstNode);
    CHECK(worstU <= 0.02);
    CHECK(worstCentre <= 0.02);
    CHECK(worstNode <= 0.02);
}

TEST_CASE("a cantilever drawn, meshed and calculated", "[setup][sweep][benchmark]")
{
    const Vec3 held(0, 0.4, 0.3);
    const Vec3 tip(kLength, 0.4, 0.3);
    const Vec3 traction(0, 0, -kLoad); // on an area of 1

    Job whole;
    const EntityId one = whole.draw(beam(), 0.25);
    whole.material({one});
    whole.hold(one, held, {0, 1, 2});
    whole.load(one, tip, c::FaceLoad::Kind::Traction, traction);
    const c::StaticResult r = whole.solve();
    CHECK(whole.allHexes());
    CHECK((r.appliedForce - traction).norm() < 1e-12);
    const double fine = tipDeflection(*whole.mesh.mesh, r);
    const std::int64_t elements = whole.mesh.mesh->elementCount();
    CHECK(elements == 640); // 40 x 4 x 4
    WARN("NFR-026-04: cantilever, " << elements
                                    << " Hex8: tip / Timoshenko = " << fine / timoshenko());
    CHECK(std::abs(fine - timoshenko()) <= 0.02 * timoshenko());

    SECTION("cut in two solids: the halves work as one")
    {
        auto pieces = g::slice(beam(), Vec3(4, 0, 0), Vec3::UnitX(), g::SliceKeep::Both, 1e-9);
        REQUIRE(pieces.has_value());
        std::vector<g::SolidEntity> halves = pieces->value_or(std::vector<g::SolidEntity>{});
        REQUIRE(halves.size() == 2);
        if (g::solidBox(halves[0]).min.x() > 1.0) {
            std::swap(halves[0], halves[1]);
        }
        Job two;
        const EntityId near = two.draw(halves[0], 0.25);
        const EntityId far = two.draw(halves[1], 0.25);
        two.material({near, far});
        two.hold(near, held, {0, 1, 2});
        two.load(far, tip, c::FaceLoad::Kind::Traction, traction);
        const c::StaticResult both = two.solve();
        CHECK(two.mesh.mesh->elementCount() == elements);
        CHECK(two.mesh.mesh->nodeCount() == whole.mesh.mesh->nodeCount());
        const double cut = tipDeflection(*two.mesh.mesh, both);
        INFO("whole " << fine << ", cut " << cut);
        CHECK(std::abs(cut - fine) <= 1e-6 * fine);
    }

    SECTION("meshed again with another size, the items still hold")
    {
        whole.resize(one, 0.5);
        const c::StaticResult coarse = whole.solve();
        CHECK(whole.mesh.mesh->elementCount() == 80); // 20 x 2 x 2
        CHECK((coarse.appliedForce - traction).norm() < 1e-12);
        const double w = tipDeflection(*whole.mesh.mesh, coarse);
        CHECK(std::abs(w - timoshenko()) <= 0.02 * timoshenko());
        CHECK(w != fine);
    }
}
