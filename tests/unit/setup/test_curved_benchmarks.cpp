#include "detail/order_elevator.hpp"
#include "frame_document.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/isoparametric.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/quadrature.hpp>
#include <fem/core/run_control.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <memory>
#include <numbers>
#include <span>
#include <sstream>
#include <stop_token>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// Feature 029, T13 (NFR-029-02): Kirsch's plate with a hole in Quad8 and
// Lame's cylinder in Hex20, drawn, meshed with the higher-order nodes on the
// geometry, given their items and calculated through setup; the same meshes
// on the chord (elevated without the curving) recorded for comparison. And a
// measurement (T09 finding): the area of a free quadrilateral skin of a
// cylinder in Quad8 and in Quad9.

namespace {

namespace s = fem::setup;
namespace c = fem::core;
namespace g = fem::geom;
using fem::geom::EntityId;
using fem::geom::Vec3;
using fem::setup::test::added;

constexpr double kPi = std::numbers::pi;
constexpr double kE = 1000.0;
constexpr double kNu = 0.3;

double relative(double value, double target)
{
    return std::abs(value - target) / std::abs(target);
}

EntityId add(g::Drawing& drawing, g::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    g::DrawingEdit edit;
    edit.added.push_back(g::Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
    return id;
}

enum class Placement : std::uint8_t { Curved, Chord };

// The mesh of the drawing in quadratic Serendipity elements: with the nodes
// on the geometry (MESH), or on the chord (the linear mesh elevated).
s::MeshContext meshed(const g::Drawing& drawing, Placement placement)
{
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = 1.0;
    options.order =
        placement == Placement::Curved ? g::ElementOrder::Quadratic : g::ElementOrder::Linear;
    auto result = fem::mesher::meshDrawing(drawing, options);
    REQUIRE(result.has_value());
    if (placement == Placement::Curved) {
        CHECK(result->report.onGeometry > 0);
        CHECK(result->report.straightened == 0);
    } else {
        const auto elevation = fem::mesher::detail::elevateToQuadratic(
            result->mesh, result->map, g::ElementFamily::Serendipity, std::stop_token{}, 0);
        REQUIRE_FALSE(elevation.cancelled);
    }
    s::MeshContext context;
    context.mesh = std::make_shared<const c::Mesh>(std::move(result->mesh));
    context.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(result->map));
    context.generation = 1;
    context.drawingRevision = drawing.revision();
    return context;
}

// A document with the material and one load case.
struct Job
{
    g::Drawing drawing;
    s::Document document;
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

    void hold(s::Targets targets, std::initializer_list<std::size_t> dofs)
    {
        s::SupportItem item{.id = {}, .targets = std::move(targets), .held = {}};
        for (const std::size_t d : dofs) {
            item.held.at(d) = true;
        }
        added(document, s::assign(document, std::move(item)));
    }

    void load(s::Targets targets, s::Action action)
    {
        added(document, s::addItem(document, s::LoadItem{.id = {},
                                                         .loadCase = loadCase,
                                                         .targets = std::move(targets),
                                                         .action = std::move(action)}));
    }

    c::StaticResult solve(const s::MeshContext& mesh)
    {
        s::CaseOutcome outcome = s::runCase(document, drawing, mesh, loadCase, c::RunControl{});
        for (const s::BuildIssue& issue : outcome.issues) {
            UNSCOPED_INFO("issue " << static_cast<int>(issue.kind) << ' ' << issue.detail);
        }
        CHECK(outcome.issues.empty());
        REQUIRE(outcome.result.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): required above.
        return std::get<c::StaticResult>(std::move(outcome.result->data));
    }
};

// The nodal average (the mean over the elements at the node) of the stress
// tensor at a node (2D: zz from the plane state, no out-of-plane shear).
Eigen::Matrix3d nodalStress(const c::Mesh& mesh, const c::StaticResult& result, c::NodeIndex node)
{
    Eigen::Matrix3d sum = Eigen::Matrix3d::Zero();
    int count = 0;
    for (c::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const auto nodes = mesh.elementNodes(e);
        for (std::size_t k = 0; k < nodes.size(); ++k) {
            if (nodes[k] != node) {
                continue;
            }
            Eigen::Matrix3d t = Eigen::Matrix3d::Zero();
            if (c::elementTypeInfo(mesh.elementType(e)).dimension == 3) {
                REQUIRE(result.solids.stressOf(e).size() == nodes.size());
                const auto& v = result.solids.stressOf(e)[k];
                t << v.xx, v.xy, v.zx, v.xy, v.yy, v.yz, v.zx, v.yz, v.zz;
            } else {
                const auto& v = result.planes.stressOf(e)[k];
                t << v.xx, v.xy, 0.0, v.xy, v.yy, 0.0, 0.0, 0.0, v.zz;
            }
            sum += t;
            ++count;
        }
    }
    REQUIRE(count > 0);
    return sum / count;
}

c::NodeIndex nodeAt(const c::Mesh& mesh, const Vec3& p)
{
    c::NodeIndex found = 0;
    while (found < mesh.nodeCount() && (mesh.nodeCoordinates(found) - p).norm() >= 1e-9) {
        ++found;
    }
    INFO("a node at " << p.x() << ", " << p.y() << ", " << p.z());
    REQUIRE(found < mesh.nodeCount());
    return found;
}

// ---------------------------------------------------------------- Kirsch

// The infinite plate with a hole of radius a under the stress S along x
// (Kirsch), in Cartesian components at (x, y).
constexpr double kHole = 1.0;
constexpr double kFar = 1.0; // S

Eigen::Matrix2d kirsch(const Vec3& p)
{
    const double r = std::hypot(p.x(), p.y());
    const double theta = std::atan2(p.y(), p.x());
    const double q = kHole * kHole / (r * r);
    const double c2 = std::cos(2.0 * theta);
    const double s2 = std::sin(2.0 * theta);
    const double rr =
        (kFar / 2.0 * (1.0 - q)) + (kFar / 2.0 * (1.0 - (4.0 * q) + (3.0 * q * q)) * c2);
    const double tt = (kFar / 2.0 * (1.0 + q)) - (kFar / 2.0 * (1.0 + (3.0 * q * q)) * c2);
    const double rt = -kFar / 2.0 * (1.0 + (2.0 * q) - (3.0 * q * q)) * s2;
    Eigen::Matrix2d polar;
    polar << rr, rt, rt, tt;
    Eigen::Matrix2d rotation; // columns: e_r, e_theta
    rotation << std::cos(theta), -std::sin(theta), std::sin(theta), std::cos(theta);
    return rotation * polar * rotation.transpose();
}

// The quarter ring r0 <= r <= r1 of the plane xy, Structured with `radial`
// by `around` divisions: edge 0 on the x axis, then the outer arc in
// `pieces` arcs, the edge on the y axis and the inner arc.
g::RegionEntity quarterRing(double r0, double r1, int radial, int around, int pieces)
{
    g::RegionEntity region;
    g::RegionLoop loop;
    loop.push_back({.shape = g::LineEntity{.start = Vec3(r0, 0, 0), .end = Vec3(r1, 0, 0)},
                    .reversed = false});
    for (int k = 0; k < pieces; ++k) {
        const double step = kPi / 2.0 / pieces;
        loop.push_back(
            {.shape =
                 g::ArcEntity{.radius = r1, .startAngle = k * step, .endAngle = (k + 1) * step},
             .reversed = false});
    }
    loop.push_back({.shape = g::LineEntity{.start = Vec3(0, r1, 0), .end = Vec3(0, r0, 0)},
                    .reversed = false});
    loop.push_back({.shape = g::ArcEntity{.radius = r0, .startAngle = 0.0, .endAngle = kPi / 2.0},
                    .reversed = true});
    region.loops.push_back(std::move(loop));
    region.mesh.method = g::RegionMethod::Structured;
    region.mesh.element = g::RegionElement::Quad;
    region.mesh.corners = {Vec3(r0, 0, 0), Vec3(r1, 0, 0), Vec3(0, r1, 0), Vec3(0, r0, 0)};
    region.mesh.divisions = std::array<int, 2>{radial, around};
    return region;
}

s::Targets edgesOf(EntityId region, std::initializer_list<int> edges)
{
    s::Targets t;
    for (const int e : edges) {
        t.regionEdges.push_back({.region = region, .loop = 0, .edge = e});
    }
    return t;
}

// The quarter of the plate a <= r <= b, in rings graded toward the hole,
// with 8 elements along the hole; the exact tractions on r = b, linear on
// each of the 8 outer arcs, and the symmetry supports.
constexpr int kAround = 8;

struct Kirsch : Job
{
    Kirsch()
    {
        // Radii in a geometric series from a to b = 5 a.
        constexpr int kRings = 5;
        constexpr int kRadial = 2;
        constexpr double kOuter = 5.0 * kHole;
        std::vector<EntityId> rings;
        for (int k = 0; k < kRings; ++k) {
            const double r0 = kHole * std::pow(kOuter / kHole, static_cast<double>(k) / kRings);
            const double r1 = kHole * std::pow(kOuter / kHole, static_cast<double>(k + 1) / kRings);
            const bool last = k + 1 == kRings;
            rings.push_back(
                add(drawing, quarterRing(r0, r1, kRadial, kAround, last ? kAround : 1)));
        }
        s::PlaneAssignmentItem plane{
            .id = {}, .targets = fem::setup::test::entities(rings), .data = {}};
        plane.data.state = c::PlaneState::PlaneStress;
        plane.data.material = "steel";
        plane.data.thickness = 1.0;
        added(document, s::assign(document, std::move(plane)));
        for (const EntityId ring : rings) {
            const bool last = ring == rings.back();
            hold(edgesOf(ring, {0}), {1});                      // y = 0: v
            hold(edgesOf(ring, {last ? kAround + 1 : 2}), {0}); // x = 0: u
        }
        for (int k = 0; k < kAround; ++k) {
            const double step = kPi / 2.0 / kAround;
            const auto traction = [&](double theta) {
                const Vec3 p = kOuter * Vec3(std::cos(theta), std::sin(theta), 0.0);
                const Eigen::Vector2d n(std::cos(theta), std::sin(theta));
                return Eigen::Vector2d(kirsch(p) * n);
            };
            load(edgesOf(rings.back(), {1 + k}), s::EdgeLoad{.kind = s::EdgeLoad::Kind::Traction,
                                                             .axes = c::EdgeAxes::Global,
                                                             .start = traction(k * step),
                                                             .end = traction((k + 1) * step),
                                                             .linear = true});
        }
    }

    // sigma_xx at (0, a), the nodal average, over S.
    double concentration(Placement placement)
    {
        const s::MeshContext mesh = meshed(drawing, placement);
        CHECK(mesh.mesh->elementCount(c::ElementType::Quad8) == mesh.mesh->elementCount());
        const c::StaticResult result = solve(mesh);
        return nodalStress(*mesh.mesh, result, nodeAt(*mesh.mesh, Vec3(0, kHole, 0)))(0, 0) / kFar;
    }
};

// ---------------------------------------------------------------- Lame

// The section a <= x <= b, 0 <= z <= h of the plane xz turned a quarter
// turn about z in `around` layers, Structured with `radial` divisions along
// x and one along z: faces 0 (y = 0) and 1 (x = 0), then 2 + k the wall of
// edge k: 2 at z = 0, 3 outside, 4 at z = h, 5 inside. The mid-edge nodes
// of the edges the revolution sweeps lie on its arcs, also inside the solid
// (REQ-029-03): an extrusion of the quarter ring would leave the inner
// rings of nodes on chords.
g::RegionEntity quarterTube(double a, double b, double height, int radial, int around)
{
    g::RegionEntity region;
    region.normal = -Vec3::UnitY();
    const std::array<Vec3, 4> p{Vec3(a, 0, 0), Vec3(b, 0, 0), Vec3(b, 0, height),
                                Vec3(a, 0, height)};
    g::RegionLoop loop;
    for (std::size_t k = 0; k < p.size(); ++k) {
        loop.push_back({.shape = g::LineEntity{.start = p.at(k), .end = p.at((k + 1) % 4)},
                        .reversed = false});
    }
    region.loops.push_back(std::move(loop));
    region.mesh.method = g::RegionMethod::Structured;
    region.mesh.element = g::RegionElement::Quad;
    // The sweep gives the first number to the sides along z (edges 1 and 3).
    region.mesh.divisions = std::array<int, 2>{1, radial};
    region.mesh.sweep = g::RegionSweep{.kind = g::SweepKind::Revolution,
                                       .axisPoint = Vec3::Zero(),
                                       .axisDirection = Vec3::UnitZ(),
                                       .angle = kPi / 2.0,
                                       .layers = {.count = around}};
    return region;
}

s::Targets facesOf(EntityId id, int face)
{
    s::Targets t;
    t.solidFaces.push_back({.solid = id, .face = face});
    return t;
}

// The largest relative errors against Lame, and where they are.
struct LameErrors
{
    double radial = 0.0;
    double hoop = 0.0;
    Vec3 radialAt = Vec3::Zero();
    Vec3 hoopAt = Vec3::Zero();
};

struct LameResult
{
    // The stresses at the 2 x 2 x 2 Barlow points (028's recovery points;
    // recorded), from the displacements, at every point for sigma_theta and
    // in the inner half (r <= (a + b) / 2) for sigma_r.
    LameErrors points;
    // The stresses the program shows at the nodes (NFR-029-02, decided in
    // 2026-12-24): solidField's Nodal average of Sxx, Syy and Sxy at every
    // element node, turned to sigma_r and sigma_theta. sigma_theta at every
    // node and sigma_r in the inner half, against their exact values;
    // sigma_r at every node against the pressure (it goes to zero at r = b).
    LameErrors nodes;
    double radialOfPressure = 0.0;
    Vec3 radialOfPressureAt = Vec3::Zero();
    double displacement = 0.0; // u_r at every node
    int elements = 0;
    int nodeValues = 0; // the element nodes checked
};

constexpr double kInner = 1.0;
constexpr double kOuterLame = 2.0;
constexpr double kPressure = 10.0;
constexpr double kHeight = 0.25;
constexpr int kQuarterTurn = 4; // the elements in the quarter turn
// The elements from a to b. The nodal stresses are those of the element's
// own field, linear in r along a radial edge, while sigma_r = A - B / r^2
// bends: with 4 through the wall the nodes miss it by 6.6% of p (the points
// of the 2 x 2 x 2 rule stay within 0.4%); 16 bring them within 1%.
constexpr int kThrough = 16;

// Plane strain: sigma_r = A - B / r^2, sigma_theta = A + B / r^2, A = p a^2 /
// (b^2 - a^2), B = A b^2; u_r = (1 + nu) / E ((1 - 2 nu) A r + B / r).
constexpr double kLameA =
    kPressure * kInner * kInner / ((kOuterLame * kOuterLame) - (kInner * kInner));
constexpr double kLameB = kLameA * kOuterLame * kOuterLame;

double lameRadial(double r)
{
    return kLameA - (kLameB / (r * r));
}

double lameHoop(double r)
{
    return kLameA + (kLameB / (r * r));
}

// The radial and hoop stresses of a tensor at p.
std::pair<double, double> polar(const Eigen::Matrix3d& t, const Vec3& p)
{
    const Vec3 er = Vec3(p.x(), p.y(), 0.0).normalized();
    const Vec3 et(-er.y(), er.x(), 0.0);
    return {er.dot(t * er), et.dot(t * et)};
}

// The stress of the isotropic material from the displacements of element
// `e` at the reference point `xi`, and where that point is.
std::pair<Eigen::Matrix3d, Vec3> stressAt(const c::Mesh& mesh, const c::StaticResult& result,
                                          c::ElementIndex e, const std::array<double, 3>& xi)
{
    c::ElementNodes nodes;
    nodes.type = mesh.elementType(e);
    const auto element = mesh.elementNodes(e);
    nodes.count = static_cast<int>(element.size());
    for (std::size_t k = 0; k < element.size(); ++k) {
        nodes.x.at(k) = mesh.nodeCoordinates(element[k]);
    }
    const auto geometry = c::evaluateGeometry(nodes, xi);
    REQUIRE(geometry.has_value());
    Eigen::Matrix3d gradient = Eigen::Matrix3d::Zero();
    for (std::size_t k = 0; k < element.size(); ++k) {
        const auto& dn = geometry->shape.dn.at(k);
        gradient += result.displacements[static_cast<std::size_t>(element[k])] *
                    Eigen::RowVector3d(dn[0], dn[1], dn[2]);
    }
    const Eigen::Matrix3d strain = 0.5 * (gradient + gradient.transpose());
    const double lambda = kE * kNu / ((1.0 + kNu) * (1.0 - (2.0 * kNu)));
    const double mu = kE / (2.0 * (1.0 + kNu));
    return {(lambda * strain.trace() * Eigen::Matrix3d::Identity()) + (2.0 * mu * strain),
            geometry->position};
}

struct Lame : Job
{
    EntityId tube{};

    Lame()
    {
        tube = add(drawing, quarterTube(kInner, kOuterLame, kHeight, kThrough, kQuarterTurn));
        s::SolidAssignmentItem item{
            .id = {}, .targets = fem::setup::test::entities({tube}), .data = {}};
        item.data.material = "steel";
        added(document, s::assign(document, std::move(item)));
        hold(facesOf(tube, 0), {1}); // y = 0: v
        hold(facesOf(tube, 1), {0}); // x = 0: u
        hold(facesOf(tube, 2), {2}); // z = 0: w
        hold(facesOf(tube, 4), {2}); // z = h: w (plane strain)
        load(facesOf(tube, 5),
             s::FaceLoad{.kind = c::FaceLoad::Kind::Pressure, .value = Vec3(kPressure, 0, 0)});
    }

    LameResult check(Placement placement)
    {
        const s::MeshContext context = meshed(drawing, placement);
        const c::Mesh& mesh = *context.mesh;
        CHECK(mesh.elementCount(c::ElementType::Hex20) == mesh.elementCount());
        CHECK(mesh.elementCount() == kThrough * kQuarterTurn);
        const c::StaticResult result = solve(context);
        LameResult out;
        out.elements = mesh.elementCount();
        const double middle = (kInner + kOuterLame) / 2.0;

        const auto barlow = c::quadrature(c::ElementFamily::Hexahedron, 3);
        REQUIRE(barlow.size() == 8);
        const auto worse = [](double error, const Vec3& x, double& largest, Vec3& at) {
            if (error > largest) {
                largest = error;
                at = x;
            }
        };
        for (c::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
            for (const auto& point : barlow) {
                const auto [stress, x] = stressAt(mesh, result, e, point.xi);
                const auto [sr, st] = polar(stress, x);
                const double r = std::hypot(x.x(), x.y());
                worse(relative(st, lameHoop(r)), x, out.points.hoop, out.points.hoopAt);
                if (r <= middle) {
                    worse(relative(sr, lameRadial(r)), x, out.points.radial, out.points.radialAt);
                }
            }
        }

        // The nodal values of the result views (solidField, Nodal).
        const c::SolidCorners corners = c::solidCorners(result);
        const auto field = [&](c::ResultQuantity q) {
            return c::solidField(result, corners, q, c::Averaging::Nodal).values;
        };
        const std::vector<float> sxx = field(c::ResultQuantity::Sxx);
        const std::vector<float> syy = field(c::ResultQuantity::Syy);
        const std::vector<float> sxy = field(c::ResultQuantity::Sxy);
        REQUIRE(corners.count() == mesh.elementCount() * 20U);
        for (std::uint32_t k = 0; k < corners.count(); ++k) {
            const Vec3 p = mesh.nodeCoordinates(corners.nodes[k]);
            Eigen::Matrix3d t = Eigen::Matrix3d::Zero();
            t(0, 0) = sxx[k];
            t(1, 1) = syy[k];
            t(0, 1) = t(1, 0) = sxy[k];
            const auto [sr, st] = polar(t, p);
            // On the chord the mid-edge nodes of the arcs are inside the
            // circle: the radii are those of the nodes.
            const double r = std::hypot(p.x(), p.y());
            worse(relative(st, lameHoop(r)), p, out.nodes.hoop, out.nodes.hoopAt);
            if (r <= middle + 1e-9) {
                worse(relative(sr, lameRadial(r)), p, out.nodes.radial, out.nodes.radialAt);
            }
            worse(std::abs(sr - lameRadial(r)) / kPressure, p, out.radialOfPressure,
                  out.radialOfPressureAt);
            ++out.nodeValues;
        }

        int endNodes = 0;
        int heldOnEnds = 0;
        for (c::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
            const Vec3 p = mesh.nodeCoordinates(n);
            const Vec3& u = result.displacements[static_cast<std::size_t>(n)];
            const double r = std::hypot(p.x(), p.y());
            // REQ-028-06: the supports on the end faces hold their middle
            // nodes too.
            if (std::abs(p.z()) < 1e-9 || std::abs(p.z() - kHeight) < 1e-9) {
                heldOnEnds += u.z() == 0.0 ? 1 : 0;
                ++endNodes;
            }
            const double exactU =
                (1.0 + kNu) / kE * (((1.0 - (2.0 * kNu)) * kLameA * r) + (kLameB / r));
            out.displacement =
                std::max(out.displacement, relative(u.dot(Vec3(p.x(), p.y(), 0.0) / r), exactU));
        }
        CHECK(out.nodeValues > 0);
        CHECK(endNodes > 0);
        CHECK(heldOnEnds == endNodes);
        return out;
    }
};

// ---------------------------------------------------------------- skins

// The area of the 2D elements with all their vertices on the cylinder
// r = 1, with a rule exact for the polynomial parts.
double lateralArea(const c::Mesh& mesh)
{
    double total = 0.0;
    c::ShapeValues shape;
    for (c::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const c::ElementType type = mesh.elementType(e);
        const auto& info = c::elementTypeInfo(type);
        if (info.dimension != 2) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        bool onSide = true;
        for (int k = 0; k < info.vertexCount; ++k) {
            const Vec3 p = mesh.nodeCoordinates(nodes[static_cast<std::size_t>(k)]);
            onSide = onSide && std::abs(std::hypot(p.x(), p.y()) - 1.0) < 1e-6;
        }
        if (!onSide) {
            continue;
        }
        // The richest rule of the family (degree 9 on quadrilaterals, 5 on
        // triangles): asking for more trips the assertion in quadrature().
        const int degree = c::maxQuadratureDegree(info.family);
        for (const auto& point : c::quadrature(info.family, degree)) {
            c::evaluateShape(type, point.xi, shape);
            Vec3 du = Vec3::Zero();
            Vec3 dv = Vec3::Zero();
            for (std::size_t k = 0; k < nodes.size(); ++k) {
                const Vec3 x = mesh.nodeCoordinates(nodes[k]);
                du += shape.dn[k][0] * x;
                dv += shape.dn[k][1] * x;
            }
            total += du.cross(dv).norm() * point.weight;
        }
    }
    return total;
}

double rateOf(std::span<const double> sizes, std::span<const double> errors)
{
    const auto n = static_cast<double>(sizes.size());
    double sx = 0.0;
    double sy = 0.0;
    double sxx = 0.0;
    double sxy = 0.0;
    for (std::size_t k = 0; k < sizes.size(); ++k) {
        const double x = std::log(sizes[k]);
        const double y = std::log(errors[k]);
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
    }
    return ((n * sxy) - (sx * sy)) / ((n * sxx) - (sx * sx));
}

} // namespace

TEST_CASE("NFR-029-02: Kirsch's plate with a hole in Quad8 on the geometry, within 2%",
          "[setup][curving][benchmark]")
{
    Kirsch plate;
    const double curved = plate.concentration(Placement::Curved);
    const double chord = plate.concentration(Placement::Chord);
    WARN("NFR-029-02 Kirsch, " << kAround << " Quad8 along the quarter of the hole: "
                               << "sigma_xx(0, a) / S = " << curved << " on the geometry (error "
                               << 100.0 * relative(curved, 3.0) << "%), " << chord
                               << " on the chord (error " << 100.0 * relative(chord, 3.0) << "%)");
    CHECK(relative(curved, 3.0) <= 0.02);
}

TEST_CASE("NFR-029-02: Lame's cylinder in Hex20 on the geometry, within 1%",
          "[setup][curving][benchmark]")
{
    Lame tube;
    const LameResult curved = tube.check(Placement::Curved);
    const LameResult chord = tube.check(Placement::Chord);
    const auto percent = [](double x) { return 100.0 * x; };
    const auto where = [](const Vec3& p) {
        std::array<char, 64> text{};
        std::snprintf(text.data(), text.size(), "(r %.4f, theta %.2f deg, z %.4f)",
                      std::hypot(p.x(), p.y()), std::atan2(p.y(), p.x()) * 180.0 / kPi, p.z());
        return std::string(text.data());
    };
    const auto line = [&](const char* name, const LameResult& r) {
        std::ostringstream text;
        text << "  " << name << ": at the Barlow points sigma_r " << percent(r.points.radial)
             << "% " << where(r.points.radialAt) << ", sigma_theta " << percent(r.points.hoop)
             << "% " << where(r.points.hoopAt) << "\n    at the nodes (Nodal, " << r.nodeValues
             << " element nodes) sigma_r " << percent(r.nodes.radial) << "% "
             << where(r.nodes.radialAt) << ", sigma_theta " << percent(r.nodes.hoop) << "% "
             << where(r.nodes.hoopAt) << ", sigma_r / p " << percent(r.radialOfPressure) << "% "
             << where(r.radialOfPressureAt) << "; u_r " << percent(r.displacement) << "%\n";
        return text.str();
    };
    WARN("NFR-029-02 Lame, " << curved.elements << " Hex20 (" << kThrough << " through, "
                             << kQuarterTurn << " in the quarter turn), the largest errors:\n"
                             << line("on the geometry", curved) << line("on the chord", chord));
    // The stresses the program shows at the nodes (NFR-029-02).
    CHECK(curved.nodes.radial <= 0.01);
    CHECK(curved.nodes.hoop <= 0.01);
    CHECK(curved.radialOfPressure <= 0.01);
    CHECK(curved.points.radial <= 0.01);
    CHECK(curved.points.hoop <= 0.01);
    CHECK(curved.displacement <= 0.01);
}

TEST_CASE("NFR-029-02: the area of a free quadrilateral skin of a cylinder, Quad8 and Quad9",
          "[setup][curving][measurement]")
{
    // A measurement, not a requirement (029 T09): the rates are printed.
    constexpr std::array kSizes{0.4, 0.2, 0.1, 0.05};
    for (const g::ElementFamily family :
         {g::ElementFamily::Serendipity, g::ElementFamily::Lagrange}) {
        const std::string name = family == g::ElementFamily::Serendipity ? "Quad8" : "Quad9";
        auto cylinder = g::makeCylinder(Vec3::Zero(), Vec3(0, 0, 1), 1.0, Vec3::UnitX(), 1e-9);
        REQUIRE(cylinder.has_value());
        cylinder->mesh.kind = g::SolidMeshKind::Surface;
        cylinder->mesh.element = g::RegionElement::Quad;
        cylinder->mesh.method = g::RegionMethod::Free;
        g::Drawing drawing;
        add(drawing, *cylinder);
        std::vector<double> errors;
        for (const double h : kSizes) {
            fem::mesher::DrawingMeshOptions options;
            options.lines.defaults.length = h;
            options.order = g::ElementOrder::Quadratic;
            options.family = family;
            auto result = fem::mesher::meshDrawing(drawing, options);
            REQUIRE(result.has_value());
            errors.push_back(relative(lateralArea(result->mesh), 2.0 * kPi));
            std::printf("NFR-029-02 cylinder skin %s: h %.3f elements %d area error %.3e "
                        "straightened %d\n",
                        name.c_str(), h, result->mesh.elementCount(), errors.back(),
                        result->report.straightened);
        }
        const double rate = rateOf(kSizes, errors);
        std::printf("NFR-029-02 cylinder skin %s: area rate %.2f\n", name.c_str(), rate);
        std::fflush(stdout);
        INFO(name << " area rate " << rate);
        CHECK(std::isfinite(rate));
    }
}
