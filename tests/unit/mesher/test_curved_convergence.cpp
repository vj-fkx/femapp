// Feature 029, T09 (NFR-029-01): the area of a disc and the volume of a
// cylinder and of a sphere, integrated with the quadratic shape functions,
// converge at rate 4 (at least 3.5) with the higher-order nodes on the
// geometry; the chord (the same meshes elevated without the curving) at rate
// 2, recorded.

#include "detail/geometry_lookup.hpp"
#include "detail/order_elevator.hpp"

#include <fem/core/element_integration.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/isoparametric.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/quadrature.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <numbers>
#include <set>
#include <span>
#include <stop_token>
#include <string>
#include <utility>
#include <vector>

namespace {

using fem::core::ElementType;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::ElementFamily;
using fem::geom::ElementOrder;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::RegionElement;
using fem::geom::Vec3;
using fem::mesher::DrawingMeshOptions;
using fem::mesher::DrawingMeshResult;

constexpr double kPi = std::numbers::pi;

void add(Drawing& drawing, fem::geom::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
    drawing.apply(edit);
}

DrawingMeshResult meshed(const Drawing& drawing, double h, ElementOrder order)
{
    DrawingMeshOptions options;
    options.lines.defaults.length = h;
    options.order = order;
    auto r = fem::mesher::meshDrawing(drawing, options);
    REQUIRE(r.has_value());
    return std::move(*r);
}

fem::core::ElementNodes nodesOf(const fem::core::Mesh& mesh, int e)
{
    fem::core::ElementNodes nodes;
    nodes.type = mesh.elementType(e);
    const auto element = mesh.elementNodes(e);
    nodes.count = static_cast<int>(element.size());
    for (std::size_t k = 0; k < element.size(); ++k) {
        nodes.x[k] = mesh.nodeCoordinates(element[k]);
    }
    return nodes;
}

// The area (2D) or volume (3D) of the elements of `dimension`, with the
// full rule of each quadratic type.
double measureOf(const fem::core::Mesh& mesh, int dimension)
{
    double total = 0.0;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const ElementType type = mesh.elementType(e);
        if (fem::core::elementTypeInfo(type).dimension != dimension) {
            continue;
        }
        REQUIRE(fem::core::elementTypeInfo(type).order == 2);
        const fem::core::ElementNodes nodes = nodesOf(mesh, e);
        for (const auto& point : fem::core::integrationRule(type, fem::core::Integration::Full)) {
            const auto g = fem::core::evaluateGeometry(nodes, point.xi);
            REQUIRE(g.has_value());
            total += g->measure * point.weight;
        }
    }
    return total;
}

// The volume inside a closed skin of quadratic area elements, by the
// divergence theorem: 1/3 of the flux of x through it, each element turned
// to face away from `inside` (the shapes are convex).
double skinVolume(const fem::core::Mesh& mesh, const Vec3& inside)
{
    double total = 0.0;
    fem::core::ShapeValues shape;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const ElementType type = mesh.elementType(e);
        const auto& info = fem::core::elementTypeInfo(type);
        if (info.dimension != 2) {
            continue;
        }
        const fem::core::ElementNodes nodes = nodesOf(mesh, e);
        const auto flux = [&](const std::array<double, 3>& xi, Vec3& x, Vec3& normal) {
            fem::core::evaluateShape(type, xi, shape);
            x.setZero();
            Vec3 du = Vec3::Zero();
            Vec3 dv = Vec3::Zero();
            for (int k = 0; k < nodes.count; ++k) {
                const auto i = static_cast<std::size_t>(k);
                x += shape.n[i] * nodes.x[i];
                du += shape.dn[i][0] * nodes.x[i];
                dv += shape.dn[i][1] * nodes.x[i];
            }
            normal = du.cross(dv);
        };
        Vec3 x;
        Vec3 normal;
        flux(info.family == fem::core::ElementFamily::Triangle
                 ? std::array<double, 3>{1.0 / 3.0, 1.0 / 3.0, 0.0}
                 : std::array<double, 3>{0.0, 0.0, 0.0},
             x, normal);
        const double sign = normal.dot(x - inside) > 0.0 ? 1.0 : -1.0;
        // x . (x_u x x_v): of degree 4 on a Tri6, at most 6 per direction on a Quad8.
        const int degree = info.family == fem::core::ElementFamily::Triangle ? 5 : 9;
        for (const auto& point : fem::core::quadrature(info.family, degree)) {
            flux(point.xi, x, normal);
            total += sign * x.dot(normal) * point.weight / 3.0;
        }
    }
    return total;
}

// The mean length of the edges of the linear mesh whose ends both lie on
// the curved boundary (`distance` below 1e-9): the size the error follows.
double boundarySize(const fem::core::Mesh& linear,
                    const std::function<double(const Vec3&)>& distance)
{
    std::set<std::pair<int, int>> edges;
    for (int e = 0; e < linear.elementCount(); ++e) {
        const auto nodes = linear.elementNodes(e);
        for (const auto& edge : fem::mesher::detail::elevationEdges(linear.elementType(e))) {
            const int a = nodes[edge[0]];
            const int b = nodes[edge[1]];
            if (distance(linear.nodeCoordinates(a)) < 1e-9 &&
                distance(linear.nodeCoordinates(b)) < 1e-9) {
                edges.emplace(std::min(a, b), std::max(a, b));
            }
        }
    }
    REQUIRE_FALSE(edges.empty());
    double sum = 0.0;
    for (const auto& [a, b] : edges) {
        sum += (linear.nodeCoordinates(a) - linear.nodeCoordinates(b)).norm();
    }
    return sum / static_cast<double>(edges.size());
}

// The least-squares slope of log(error) over log(size).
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

struct Rates
{
    double curved = 0.0;
    double chord = 0.0;
};

enum class Measure : std::uint8_t { Area, Volume, Skin };

// The relative errors of the curved and of the chord meshes of `drawing` at
// the sizes `hs`, and their rates; printed.
Rates convergence(const std::string& name, const Drawing& drawing, std::span<const double> hs,
                  double exact, Measure measure, const Vec3& inside,
                  const std::function<double(const Vec3&)>& distance, bool allCurved = true)
{
    std::vector<double> sizes;
    std::vector<double> curved;
    std::vector<double> chord;
    const auto valueOf = [&](const fem::core::Mesh& mesh) {
        switch (measure) {
        case Measure::Area:
            return measureOf(mesh, 2);
        case Measure::Volume:
            return measureOf(mesh, 3);
        case Measure::Skin:
            return skinVolume(mesh, inside);
        }
        return 0.0;
    };
    for (const double h : hs) {
        DrawingMeshResult linear = meshed(drawing, h, ElementOrder::Linear);
        sizes.push_back(boundarySize(linear.mesh, distance));
        const DrawingMeshResult quadratic = meshed(drawing, h, ElementOrder::Quadratic);
        // REQ-029-06: an edge sent back to the chord would mix in the chord's
        // rate; these sizes are fine enough that none is (but see the sphere
        // skin).
        if (allCurved) {
            CHECK(quadratic.report.straightened == 0);
        }
        curved.push_back(std::abs(valueOf(quadratic.mesh) - exact) / exact);
        // The chord: the linear mesh elevated, without the curving.
        const auto elevation = fem::mesher::detail::elevateToQuadratic(
            linear.mesh, linear.map, ElementFamily::Serendipity, std::stop_token{}, 0);
        REQUIRE_FALSE(elevation.cancelled);
        chord.push_back(std::abs(valueOf(linear.mesh) - exact) / exact);
        std::printf("NFR-029-01 %s: h %.4f size %.5f elements %d curved %.3e chord %.3e "
                    "straightened %d\n",
                    name.c_str(), h, sizes.back(), quadratic.mesh.elementCount(), curved.back(),
                    chord.back(), quadratic.report.straightened);
    }
    const Rates rates{.curved = rateOf(sizes, curved), .chord = rateOf(sizes, chord)};
    std::printf("NFR-029-01 %s: rate %.2f with the geometry, %.2f on the chord\n", name.c_str(),
                rates.curved, rates.chord);
    std::fflush(stdout);
    return rates;
}

fem::geom::RegionEntity disc(RegionElement element)
{
    fem::geom::RegionEntity region;
    region.loops.push_back(
        {{.shape = fem::geom::CircleEntity{.center = Vec3::Zero(), .radius = 1.0}}});
    region.mesh.element = element;
    return region;
}

double toCircle(const Vec3& x)
{
    return std::abs(x.norm() - 1.0);
}

double toCylinder(const Vec3& x)
{
    return std::abs(std::hypot(x.x(), x.y()) - 1.0);
}

void checkRates(const Rates& rates)
{
    CHECK(rates.curved >= 3.5);
    CHECK(rates.chord > 1.5);
    CHECK(rates.chord < 2.5);
}

} // namespace

TEST_CASE("NFR-029-01: the area of a disc in Tri6 and Quad8 converges at rate 4",
          "[mesher][curving][verification]")
{
    // The free Quad4 mesh at 0.4 has elements with two sides on the circle,
    // which curving flattens at their corner: sent back to the chord.
    constexpr std::array kSizes{0.2, 0.1, 0.05, 0.025};
    for (const RegionElement element : {RegionElement::Tri, RegionElement::Quad}) {
        Drawing drawing;
        add(drawing, disc(element));
        checkRates(convergence(element == RegionElement::Tri ? "disc Tri6" : "disc Quad8", drawing,
                               kSizes, kPi, Measure::Area, Vec3::Zero(), toCircle));
    }
}

TEST_CASE("NFR-029-01: the volume of a swept cylinder in Hex20 and Wedge15 converges at rate 4",
          "[mesher][curving][verification]")
{
    // Halving by sqrt(2) from 0.25 (at 0.5 the section has elements with two
    // sides on the circle, sent back to the chord).
    constexpr std::array kSizes{0.25, 0.177, 0.125, 0.088};
    for (const RegionElement element : {RegionElement::Quad, RegionElement::Tri}) {
        auto cylinder =
            fem::geom::makeCylinder(Vec3::Zero(), Vec3(0, 0, 1), 1.0, Vec3::UnitX(), 1e-9);
        REQUIRE(cylinder.has_value());
        cylinder->mesh.element = element;
        Drawing drawing;
        add(drawing, *cylinder);
        checkRates(
            convergence(element == RegionElement::Quad ? "cylinder Hex20" : "cylinder Wedge15",
                        drawing, kSizes, kPi, Measure::Volume, Vec3::Zero(), toCylinder));
    }
}

TEST_CASE("NFR-029-01: the volume of a swept sphere converges at rate 4",
          "[mesher][curving][verification]")
{
    constexpr std::array kSizes{0.35, 0.25, 0.175, 0.125};
    for (const RegionElement element : {RegionElement::Quad, RegionElement::Tri}) {
        auto sphere = fem::geom::makeSphere(fem::geom::WorkPlane{}, Vec3::Zero(), 1.0, 1e-9);
        REQUIRE(sphere.has_value());
        sphere->mesh.element = element;
        Drawing drawing;
        add(drawing, *sphere);
        checkRates(convergence(element == RegionElement::Quad ? "sphere Hex20" : "sphere Wedge15",
                               drawing, kSizes, 4.0 * kPi / 3.0, Measure::Volume, Vec3::Zero(),
                               toCircle));
    }
}

TEST_CASE("NFR-029-01: the volume inside the Tri6 skins of a cylinder and a sphere converges at "
          "rate 4",
          "[mesher][curving][verification]")
{
    constexpr std::array kSizes{0.4, 0.2, 0.1, 0.05};
    {
        auto cylinder =
            fem::geom::makeCylinder(Vec3::Zero(), Vec3(0, 0, 1), 1.0, Vec3::UnitX(), 1e-9);
        REQUIRE(cylinder.has_value());
        cylinder->mesh.kind = fem::geom::SolidMeshKind::Surface;
        cylinder->mesh.element = RegionElement::Tri;
        Drawing drawing;
        add(drawing, *cylinder);
        checkRates(convergence("cylinder skin", drawing, kSizes, kPi, Measure::Skin,
                               Vec3(0, 0, 0.5), toCylinder));
    }
    {
        auto sphere = fem::geom::makeSphere(fem::geom::WorkPlane{}, Vec3::Zero(), 1.0, 1e-9);
        REQUIRE(sphere.has_value());
        sphere->mesh.kind = fem::geom::SolidMeshKind::Surface;
        sphere->mesh.element = RegionElement::Tri;
        Drawing drawing;
        add(drawing, *sphere);
        // Near the poles the mean (u, v) of the corners (design §5.1, 4) is
        // far from the middle of the edge, and a few dozen edges there go
        // back to the chord at every size; the rate still holds.
        checkRates(convergence("sphere skin", drawing, kSizes, 4.0 * kPi / 3.0, Measure::Skin,
                               Vec3::Zero(), toCircle, false));
    }
}
