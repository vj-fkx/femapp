// Feature 022, T06 and T07 (design §5.7, §5.8; REQ-022-04, 05, 07 to 10):
// the free mesh of one region from its divided border, in Tri3 and all
// Quad4; the recombination, the splitting and the smoothing.

#include "detail/planar_mesh.hpp"
#include "detail/quad_split.hpp"
#include "detail/size_field.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/mesher/free_mesher.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <numbers>
#include <stop_token>
#include <utility>
#include <vector>

namespace {

namespace geom = fem::geom;
namespace mesher = fem::mesher;
namespace detail = fem::mesher::detail;
using geom::Vec3;
using mesher::BorderRun;
using mesher::FreeInput;
using mesher::RegionMesh;
using Vec2 = detail::Vec2;

constexpr double kPi = std::numbers::pi;

// A FreeInput built loop by loop in the plane z = 0.
struct Builder
{
    FreeInput in;

    explicit Builder(double h, geom::RegionElement element = geom::RegionElement::Tri)
    {
        in.size = std::make_shared<const detail::SizeField>(h);
        in.element = element;
    }

    [[nodiscard]] bool quad() const { return in.element == geom::RegionElement::Quad; }

    std::int32_t place(int loop, int edge, bool bar = false)
    {
        in.places.push_back({.loop = loop, .edge = edge, .side = -1, .bar = bar, .run = -1});
        return static_cast<std::int32_t>(in.places.size() - 1);
    }

    std::int32_t node(const Vec3& p, std::int32_t place)
    {
        in.nodes.push_back({.point = p, .place = place});
        return static_cast<std::int32_t>(in.nodes.size() - 1);
    }

    // Segments of length about h, even for a Quad region.
    [[nodiscard]] int segments(double length, double h) const
    {
        int n = std::max(1, static_cast<int>(std::ceil((length / h) - 1e-9)));
        if (quad() && n % 2 != 0) {
            ++n;
        }
        return n;
    }

    // A straight run from node a to node b, divided.
    BorderRun straight(std::int32_t a, std::int32_t b, double h, std::int32_t place,
                       bool frozen = false)
    {
        const Vec3 p = in.nodes[static_cast<std::size_t>(a)].point;
        const Vec3 q = in.nodes[static_cast<std::size_t>(b)].point;
        const int n = segments((q - p).norm(), h);
        BorderRun run{.nodes = {a}, .curve = -1, .at = {}, .frozen = frozen, .place = place};
        for (int k = 1; k < n; ++k) {
            run.nodes.push_back(node(p + ((q - p) * (static_cast<double>(k) / n)), place));
        }
        run.nodes.push_back(b);
        return run;
    }

    // A polygon loop, one run per side.
    void polygon(const std::vector<Vec3>& corners, double h, bool frozen = false)
    {
        const int loop = static_cast<int>(in.loops.size());
        std::vector<std::int32_t> ends;
        ends.reserve(corners.size());
        for (std::size_t k = 0; k < corners.size(); ++k) {
            ends.push_back(node(corners[k], place(loop, static_cast<int>(k))));
        }
        std::vector<BorderRun> runs;
        for (std::size_t k = 0; k < corners.size(); ++k) {
            const std::int32_t at = place(loop, static_cast<int>(k));
            runs.push_back(straight(ends[k], ends[(k + 1) % ends.size()], h, at, frozen));
        }
        in.loops.push_back(std::move(runs));
    }

    // A whole circle, one run on the curve.
    void circle(const Vec3& center, double radius, double h)
    {
        const int loop = static_cast<int>(in.loops.size());
        const std::int32_t at = place(loop, 0);
        in.curves.push_back(
            std::make_shared<const geom::ArcCurve>(center, radius, Vec3::UnitZ(), 0.0, 2 * kPi));
        const auto curve = static_cast<std::int32_t>(in.curves.size() - 1);
        const int n = std::max(segments(2 * kPi * radius, h), quad() ? 8 : 6);
        BorderRun run{.nodes = {}, .curve = curve, .at = {}, .frozen = false, .place = at};
        for (int k = 0; k < n; ++k) {
            const double t = 2 * kPi * k / n;
            run.nodes.push_back(node(in.curves.back()->point(t), at));
            run.at.push_back(t);
        }
        run.nodes.push_back(run.nodes.front());
        run.at.push_back(2 * kPi);
        in.loops.push_back({std::move(run)});
    }
};

std::vector<Vec3> square(double x, double y, double size)
{
    return {Vec3(x, y, 0), Vec3(x + size, y, 0), Vec3(x + size, y + size, 0), Vec3(x, y + size, 0)};
}

// Every element edge in one or two elements; the edges in one lie on the
// border; every node used.
void checkConformity(const RegionMesh& mesh)
{
    std::map<std::pair<std::int32_t, std::int32_t>, int> edges;
    std::vector<bool> used(mesh.nodes.size(), false);
    for (const auto& element : mesh.elements) {
        for (std::size_t k = 0; k < element.size(); ++k) {
            const std::int32_t a = element[k];
            const std::int32_t b = element[(k + 1) % element.size()];
            REQUIRE(a != b);
            ++edges[std::minmax(a, b)];
            used[static_cast<std::size_t>(a)] = true;
        }
    }
    CHECK(std::ranges::all_of(used, [](bool u) { return u; }));
    for (const auto& [edge, count] : edges) {
        REQUIRE(count <= 2);
        if (count == 1) {
            const std::int32_t pa = mesh.place[static_cast<std::size_t>(edge.first)];
            const std::int32_t pb = mesh.place[static_cast<std::size_t>(edge.second)];
            REQUIRE(pa >= 0);
            REQUIRE(pb >= 0);
            CHECK_FALSE(mesh.places[static_cast<std::size_t>(pa)].bar);
        }
    }
}

double signedArea(const RegionMesh& mesh, const std::vector<std::int32_t>& element)
{
    double area = 0.0;
    for (std::size_t k = 0; k < element.size(); ++k) {
        const Vec3& a = mesh.nodes[static_cast<std::size_t>(element[k])];
        const Vec3& b = mesh.nodes[static_cast<std::size_t>(element[(k + 1) % element.size()])];
        area += (a.x() * b.y()) - (a.y() * b.x());
    }
    return 0.5 * area;
}

double totalArea(const RegionMesh& mesh)
{
    double total = 0.0;
    for (const auto& element : mesh.elements) {
        total += signedArea(mesh, element);
    }
    return total;
}

// The angles of an element in degrees.
std::vector<double> anglesOf(const RegionMesh& mesh, const std::vector<std::int32_t>& element)
{
    std::vector<double> angles;
    const std::size_t n = element.size();
    for (std::size_t k = 0; k < n; ++k) {
        const Vec3& prev = mesh.nodes[static_cast<std::size_t>(element[(k + n - 1) % n])];
        const Vec3& here = mesh.nodes[static_cast<std::size_t>(element[k])];
        const Vec3& next = mesh.nodes[static_cast<std::size_t>(element[(k + 1) % n])];
        const Vec3 u = (next - here).normalized();
        const Vec3 v = (prev - here).normalized();
        angles.push_back(std::acos(std::clamp(u.dot(v), -1.0, 1.0)) * 180.0 / kPi);
    }
    return angles;
}

bool allOf(const RegionMesh& mesh, fem::core::ElementType type)
{
    return std::ranges::all_of(mesh.types, [&](auto t) { return t == type; });
}

} // namespace

TEST_CASE("the quality of a quad", "[mesher][free]")
{
    CHECK(std::abs(detail::quadQuality(Vec2(0, 0), Vec2(1, 0), Vec2(1, 1), Vec2(0, 1)) - 1.0) <
          1e-12);
    // A rhombus of 60 and 120 degrees: 1 - 30/90.
    const Vec2 c(1.5, std::numbers::sqrt3 / 2);
    CHECK(std::abs(detail::quadQuality(Vec2(0, 0), Vec2(1, 0), c, c - Vec2(1, 0)) - (2.0 / 3.0)) <
          1e-9);
    // Not convex.
    CHECK(detail::quadQuality(Vec2(0, 0), Vec2(2, 0), Vec2(0.5, 0.5), Vec2(0, 2)) == 0.0);
}

TEST_CASE("two triangles of a square become four quads", "[mesher][free]")
{
    // REQ-022-08: the square split by a diagonal; its border constrained.
    detail::PlanarMesh tri;
    tri.points = {Vec2(0, 0), Vec2(2, 0), Vec2(2, 2), Vec2(0, 2)};
    tri.place.assign(4, {});
    tri.inputPoint = {0, 1, 2, 3};
    tri.elements = {{0, 1, 2, -1}, {0, 2, 3, -1}};
    for (std::int32_t k = 0; k < 4; ++k) {
        tri.constrained.push_back({.a = k, .b = (k + 1) % 4, .run = k, .atA = 0.0, .atB = 1.0});
    }
    int asked = 0;
    const detail::EdgeMiddle middle = [&](const detail::RunEdge& e, std::int32_t& input) {
        ++asked;
        input = -1;
        return 0.5 * (tri.points[static_cast<std::size_t>(e.a)] +
                      tri.points[static_cast<std::size_t>(e.b)]);
    };
    const detail::PlanarMesh quads = detail::recombineAndSplit(tri, middle);
    CHECK(asked == 4);
    // One quad split in four: the 4 corners, 4 middles and the center.
    CHECK(quads.elements.size() == 4);
    CHECK(quads.points.size() == 9);
    CHECK(std::ranges::all_of(quads.elements, [](const auto& e) { return e[3] >= 0; }));
    CHECK(quads.constrained.size() == 8);
    CHECK(std::abs(detail::minAngle(quads) - 90.0) < 1e-9);
    CHECK_FALSE(detail::hasInverted(quads));
    // The middles keep the run, at the middle parameter.
    for (const detail::RunEdge& e : quads.constrained) {
        const std::int32_t m = e.a >= 4 ? e.a : e.b;
        CHECK(quads.place[static_cast<std::size_t>(m)].run == e.run);
        CHECK(quads.place[static_cast<std::size_t>(m)].at == 0.5);
    }
}

TEST_CASE("a triangle alone is split in three quads", "[mesher][free]")
{
    detail::PlanarMesh tri;
    tri.points = {Vec2(0, 0), Vec2(1, 0), Vec2(0.5, 0.9)};
    tri.place.assign(3, {});
    tri.inputPoint = {0, 1, 2};
    tri.elements = {{0, 1, 2, -1}};
    const detail::PlanarMesh quads =
        detail::recombineAndSplit(tri, [](const detail::RunEdge&, std::int32_t& input) {
            input = -1;
            return Vec2::Zero();
        });
    CHECK(quads.elements.size() == 3);
    CHECK(quads.points.size() == 7);
    CHECK_FALSE(detail::hasInverted(quads));
}

TEST_CASE("smoothing moves a node back and never makes worse", "[mesher][free]")
{
    // REQ-022-09: a 2 x 2 grid of quads with its middle node off center.
    detail::PlanarMesh grid;
    for (int j = 0; j <= 2; ++j) {
        for (int i = 0; i <= 2; ++i) {
            grid.points.emplace_back(i, j);
        }
    }
    grid.points[4] = Vec2(1.4, 0.7);
    grid.place.assign(9, {});
    grid.inputPoint.assign(9, -1);
    grid.elements = {{0, 1, 4, 3}, {1, 2, 5, 4}, {3, 4, 7, 6}, {4, 5, 8, 7}};
    std::vector<bool> fixed(9, true);
    fixed[4] = false;
    const double before = detail::minAngle(grid);
    detail::smooth(grid, fixed);
    CHECK(detail::minAngle(grid) >= before);
    CHECK((grid.points[4] - Vec2(1, 1)).norm() < 1e-9);
    // A fixed node stays.
    CHECK(grid.points[0] == Vec2(0, 0));
}

TEST_CASE("an inverted element is found", "[mesher][free]")
{
    detail::PlanarMesh m;
    m.points = {Vec2(0, 0), Vec2(1, 0), Vec2(0, 1), Vec2(1, 1)};
    m.elements = {{0, 1, 2, -1}, {1, 2, 3, -1}}; // the second is clockwise
    CHECK(detail::hasInverted(m));
    m.elements = {{0, 1, 2, -1}, {1, 3, 2, -1}};
    CHECK_FALSE(detail::hasInverted(m));
}

TEST_CASE("a square in Tri3", "[mesher][free]")
{
    // REQ-022-04, 05, 07
    Builder b(0.25);
    b.polygon(square(0, 0, 1), 0.25);
    const auto mesh = mesher::freeRegionMesh(b.in);
    REQUIRE(mesh.has_value());
    CHECK(allOf(*mesh, fem::core::ElementType::Tri3));
    CHECK(mesh->elements.size() >= 16);
    checkConformity(*mesh);
    CHECK(std::abs(totalArea(*mesh) - 1.0) < 1e-9);
    CHECK(mesh->minAngle >= 20.0);
    // The input nodes first, in order.
    for (std::size_t k = 0; k < b.in.nodes.size(); ++k) {
        REQUIRE(k < mesh->input.size());
        CHECK(mesh->input[k] == static_cast<std::int32_t>(k));
        CHECK(mesh->nodes[k] == b.in.nodes[k].point);
    }
    // The border runs are edges of the mesh.
    CHECK(mesh->runEdges.size() >= 16);
}

TEST_CASE("a square all in Quad4", "[mesher][free]")
{
    // REQ-022-08, 09
    Builder b(0.2, geom::RegionElement::Quad);
    b.polygon(square(0, 0, 1), 0.2);
    const auto mesh = mesher::freeRegionMesh(b.in);
    REQUIRE(mesh.has_value());
    CHECK(allOf(*mesh, fem::core::ElementType::Quad4));
    checkConformity(*mesh);
    CHECK(std::abs(totalArea(*mesh) - 1.0) < 1e-9);
    for (const auto& element : mesh->elements) {
        for (const double angle : anglesOf(*mesh, element)) {
            CHECK(angle >= 10.0);
            CHECK(angle <= 170.0);
        }
    }
    // Every node of the division is a node of the mesh (the odd ones are
    // the fixed middles).
    for (std::size_t k = 0; k < b.in.nodes.size(); ++k) {
        CHECK(std::ranges::find(mesh->input, static_cast<std::int32_t>(k)) != mesh->input.end());
    }
}

TEST_CASE("a plate with three holes", "[mesher][free]")
{
    // REQ-022-04: the holes are left out.
    for (const auto element : {geom::RegionElement::Tri, geom::RegionElement::Quad}) {
        Builder b(0.5, element);
        b.polygon({Vec3(0, 0, 0), Vec3(10, 0, 0), Vec3(10, 4, 0), Vec3(0, 4, 0)}, 0.5);
        b.circle(Vec3(2, 2, 0), 0.8, 0.5);
        b.circle(Vec3(5, 2, 0), 0.5, 0.5);
        b.polygon(square(7.5, 1.5, 1.0), 0.5);
        const auto mesh = mesher::freeRegionMesh(b.in);
        REQUIRE(mesh.has_value());
        checkConformity(*mesh);
        for (const auto& e : mesh->elements) {
            Vec3 c = Vec3::Zero();
            for (const std::int32_t n : e) {
                c += mesh->nodes[static_cast<std::size_t>(n)];
            }
            c /= static_cast<double>(e.size());
            CHECK((c - Vec3(2, 2, 0)).norm() > 0.6);
            CHECK((c - Vec3(5, 2, 0)).norm() > 0.3);
            CHECK_FALSE((c.x() > 7.5 && c.x() < 8.5 && c.y() > 1.5 && c.y() < 2.5));
        }
        // The area less the holes, within the chords of the circles (about
        // 0.13 and 0.10 at these divisions; the mesh is the larger).
        const double area = 40.0 - (kPi * (0.64 + 0.25)) - 1.0;
        CHECK(totalArea(*mesh) >= area - 1e-9);
        CHECK(totalArea(*mesh) - area < 0.3);
    }
}

TEST_CASE("the nodes of a disc lie on its circle", "[mesher][free]")
{
    // REQ-022-05: the new border nodes on the curve.
    for (const auto element : {geom::RegionElement::Tri, geom::RegionElement::Quad}) {
        Builder b(0.3, element);
        b.circle(Vec3(1, -2, 0), 2.0, 0.6);
        const auto mesh = mesher::freeRegionMesh(b.in);
        REQUIRE(mesh.has_value());
        checkConformity(*mesh);
        for (std::size_t n = 0; n < mesh->nodes.size(); ++n) {
            if (mesh->place[n] >= 0) {
                CHECK(std::abs((mesh->nodes[n] - Vec3(1, -2, 0)).norm() - 2.0) < 1e-9);
            }
        }
    }
}

TEST_CASE("a side on a spline", "[mesher][free]")
{
    Builder b(0.4);
    // The bottom side: a quadratic spline from (0, 0) to (4, 0) bending down.
    auto spline = std::make_shared<const geom::NurbsCurve>(
        2, std::vector{Vec3(0, 0, 0), Vec3(2, -1, 0), Vec3(4, 0, 0)},
        std::vector{0.0, 0.0, 0.0, 1.0, 1.0, 1.0}, std::vector<double>{}, false);
    b.in.curves.push_back(spline);
    const std::int32_t bottom = b.place(0, 0);
    const std::int32_t p0 = b.node(Vec3(0, 0, 0), bottom);
    const std::int32_t p1 = b.node(Vec3(4, 0, 0), b.place(0, 1));
    const std::int32_t p2 = b.node(Vec3(4, 2, 0), b.place(0, 2));
    const std::int32_t p3 = b.node(Vec3(0, 2, 0), b.place(0, 3));
    BorderRun curved{.nodes = {p0}, .curve = 0, .at = {0.0}, .frozen = false, .place = bottom};
    for (int k = 1; k < 10; ++k) {
        const double t = k / 10.0;
        curved.nodes.push_back(b.node(spline->point(t), bottom));
        curved.at.push_back(t);
    }
    curved.nodes.push_back(p1);
    curved.at.push_back(1.0);
    b.in.loops.push_back({curved, b.straight(p1, p2, 0.4, b.place(0, 1)),
                          b.straight(p2, p3, 0.4, b.place(0, 2)),
                          b.straight(p3, p0, 0.4, b.place(0, 3))});
    const auto mesh = mesher::freeRegionMesh(b.in);
    REQUIRE(mesh.has_value());
    checkConformity(*mesh);
    for (std::size_t n = 0; n < mesh->nodes.size(); ++n) {
        if (mesh->place[n] == bottom) {
            CHECK(geom::closestPoint(*spline, mesh->nodes[n], 1e-12).distance < 1e-9);
        }
    }
}

TEST_CASE("sharp corners of 10 and 1 degrees", "[mesher][free]")
{
    // REQ-022-05: the angle holds away from the corners under 60 degrees.
    for (const double degrees : {10.0, 1.0}) {
        const double a = degrees * kPi / 180.0;
        const Vec3 apex(0, 0, 0);
        const Vec3 p(4, 0, 0);
        const Vec3 q(4 * std::cos(a), 4 * std::sin(a), 0);
        Builder b(0.3);
        b.polygon({apex, p, q}, 0.3);
        const auto mesh = mesher::freeRegionMesh(b.in);
        REQUIRE(mesh.has_value());
        checkConformity(*mesh);
        CHECK(totalArea(*mesh) > 0.0);
        if (degrees == 10.0) {
            for (const auto& element : mesh->elements) {
                const bool sharp = std::ranges::any_of(element, [&](std::int32_t n) {
                    return (mesh->nodes[static_cast<std::size_t>(n)] - apex).norm() < 1e-12;
                });
                if (sharp) {
                    continue;
                }
                for (const double angle : anglesOf(*mesh, element)) {
                    CHECK(angle >= 20.0 - 1e-6);
                }
            }
        }
    }
}

TEST_CASE("a bar and a point inside a region", "[mesher][free]")
{
    // REQ-022-13: the bar is a chain of mesh edges; the point a node.
    for (const auto element : {geom::RegionElement::Tri, geom::RegionElement::Quad}) {
        Builder b(0.25, element);
        b.polygon(square(0, 0, 2), 0.25);
        const std::int32_t barPlace = b.place(0, -1, true);
        const std::int32_t s = b.node(Vec3(0.5, 1.0, 0), barPlace);
        const std::int32_t e = b.node(Vec3(1.5, 1.0, 0), barPlace);
        b.in.bars.push_back(b.straight(s, e, 0.25, barPlace));
        const std::int32_t point = b.node(Vec3(0.4, 1.6, 0), -1);
        b.in.points.push_back(point);
        const auto mesh = mesher::freeRegionMesh(b.in);
        REQUIRE(mesh.has_value());
        checkConformity(*mesh);
        // The bar run is the last run: after the four sides.
        const std::int32_t barRun = 4;
        std::vector<RegionMesh::RunEdge> along;
        for (const auto& edge : mesh->runEdges) {
            if (edge.run == barRun) {
                along.push_back(edge);
            }
        }
        REQUIRE_FALSE(along.empty());
        double length = 0.0;
        for (const auto& edge : along) {
            const Vec3& a = mesh->nodes[static_cast<std::size_t>(edge.a)];
            const Vec3& c = mesh->nodes[static_cast<std::size_t>(edge.b)];
            CHECK(std::abs(a.y() - 1.0) < 1e-12);
            CHECK(std::abs(c.y() - 1.0) < 1e-12);
            length += (c - a).norm();
        }
        CHECK(std::abs(length - 1.0) < 1e-9);
        CHECK(std::ranges::find(mesh->input, point) != mesh->input.end());
    }
}

TEST_CASE("a cancelled free mesh", "[mesher][free]")
{
    // REQ-022-18
    Builder b(0.1);
    b.polygon(square(0, 0, 1), 0.1);
    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source stop;
    stop.request_stop();
    const auto mesh = mesher::freeRegionMesh(b.in, stop.get_token());
    REQUIRE_FALSE(mesh.has_value());
    CHECK(mesh.error() == mesher::FreeFailure::Cancelled);
}
