// Feature 022, T03 and T05 (design §5.2, §5.6): the constrained Delaunay
// triangulation (REQ-022-04, NFR-022-02, NFR-022-04) and its refinement
// (REQ-022-05): squares, holes, bars, collinear and cocircular points,
// thousands of random polygons with a fixed seed, the minimum angle, the
// size, the points on the curve, acute corners, frozen runs and the limits.

#include "detail/cdt.hpp"
#include "detail/predicates.hpp"

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <stop_token>
#include <utility>
#include <vector>

namespace {

using fem::mesher::detail::CdtError;
using fem::mesher::detail::CdtInput;
using fem::mesher::detail::CdtRun;
using fem::mesher::detail::isConstrainedDelaunay;
using fem::mesher::detail::orient2d;
using fem::mesher::detail::PlanarMesh;
using fem::mesher::detail::RefineOptions;
using fem::mesher::detail::triangulate;
using fem::mesher::detail::Vec2;

constexpr double kMinAngle = 20.7; // degrees, from maxRatio = sqrt(2)
constexpr double kDeg = 180.0 / std::numbers::pi;

std::size_t ix(std::int32_t i)
{
    return static_cast<std::size_t>(i);
}

// A deterministic generator, the same on every platform.
class Rng
{
public:
    explicit Rng(std::uint64_t seed)
        : m_state(seed)
    {}

    double uniform(double lo, double hi)
    {
        m_state += 0x9E3779B97F4A7C15ULL;
        std::uint64_t z = m_state;
        z = (z ^ (z >> 30U)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27U)) * 0x94D049BB133111EBULL;
        z ^= z >> 31U;
        const double u = static_cast<double>(z >> 11U) * 0x1.0p-53;
        return lo + (hi - lo) * u;
    }

private:
    std::uint64_t m_state;
};

// A closed loop run over points first .. first + count - 1.
CdtRun loopRun(std::int32_t first, std::int32_t count)
{
    CdtRun run;
    for (std::int32_t i = 0; i < count; ++i) {
        run.points.push_back(first + i);
    }
    run.closed = true;
    return run;
}

std::int32_t addPolygon(CdtInput& input, const std::vector<Vec2>& polygon)
{
    const auto first = static_cast<std::int32_t>(input.points.size());
    input.points.insert(input.points.end(), polygon.begin(), polygon.end());
    input.runs.push_back(loopRun(first, static_cast<std::int32_t>(polygon.size())));
    return first;
}

std::vector<Vec2> rectangle(double x0, double y0, double x1, double y1)
{
    return {Vec2(x0, y0), Vec2(x1, y0), Vec2(x1, y1), Vec2(x0, y1)};
}

double polygonArea(const std::vector<Vec2>& p)
{
    double a = 0.0;
    for (std::size_t i = 0; i < p.size(); ++i) {
        const Vec2& u = p[i];
        const Vec2& v = p[(i + 1) % p.size()];
        a += u.x() * v.y() - u.y() * v.x();
    }
    return 0.5 * std::abs(a);
}

std::array<Vec2, 3> corners(const PlanarMesh& mesh, std::size_t t)
{
    const auto& e = mesh.elements[t];
    return {mesh.points[ix(e[0])], mesh.points[ix(e[1])], mesh.points[ix(e[2])]};
}

double meshArea(const PlanarMesh& mesh)
{
    double a = 0.0;
    for (std::size_t t = 0; t < mesh.elements.size(); ++t) {
        const auto c = corners(mesh, t);
        a += 0.5 * ((c[1] - c[0]).x() * (c[2] - c[0]).y() - (c[1] - c[0]).y() * (c[2] - c[0]).x());
    }
    return a;
}

bool allCounterclockwise(const PlanarMesh& mesh)
{
    for (std::size_t t = 0; t < mesh.elements.size(); ++t) {
        const auto c = corners(mesh, t);
        if (!(orient2d(c[0], c[1], c[2]) > 0.0) || mesh.elements[t][3] != -1) {
            return false;
        }
    }
    return true;
}

double minAngle(const PlanarMesh& mesh, std::size_t t)
{
    const auto c = corners(mesh, t);
    double m = 180.0;
    for (std::size_t k = 0; k < 3; ++k) {
        const Vec2 u = c[(k + 1) % 3] - c[k];
        const Vec2 v = c[(k + 2) % 3] - c[k];
        m = std::min(m, kDeg * std::atan2(std::abs(u.x() * v.y() - u.y() * v.x()), u.dot(v)));
    }
    return m;
}

double circumradius(const PlanarMesh& mesh, std::size_t t)
{
    const auto c = corners(mesh, t);
    const double a = (c[1] - c[2]).norm();
    const double b = (c[0] - c[2]).norm();
    const double d = (c[0] - c[1]).norm();
    const Vec2 u = c[1] - c[0];
    const Vec2 v = c[2] - c[0];
    return a * b * d / (2.0 * std::abs(u.x() * v.y() - u.y() * v.x()));
}

Vec2 centroid(const PlanarMesh& mesh, std::size_t t)
{
    const auto c = corners(mesh, t);
    return (c[0] + c[1] + c[2]) / 3.0;
}

bool hasEdge(const PlanarMesh& mesh, std::int32_t a, std::int32_t b)
{
    for (const auto& e : mesh.elements) {
        for (std::size_t k = 0; k < 3; ++k) {
            if (e[k] == a && e[(k + 1) % 3] == b) {
                return true;
            }
            if (e[k] == b && e[(k + 1) % 3] == a) {
                return true;
            }
        }
    }
    return false;
}

// No directed edge twice (no overlap, so every edge in one or two
// triangles), every constrained edge an edge (conformity, NFR-022-04).
bool conforming(const PlanarMesh& mesh)
{
    std::vector<std::pair<std::int32_t, std::int32_t>> edges;
    for (const auto& e : mesh.elements) {
        for (std::size_t k = 0; k < 3; ++k) {
            edges.emplace_back(e[k], e[(k + 1) % 3]);
        }
    }
    std::ranges::sort(edges);
    if (std::ranges::adjacent_find(edges) != edges.end()) {
        return false; // the same directed edge twice: overlap
    }
    for (const auto& r : mesh.constrained) {
        if (!hasEdge(mesh, r.a, r.b)) {
            return false;
        }
    }
    return mesh.points.size() == mesh.place.size() && mesh.points.size() == mesh.inputPoint.size();
}

// A random star-shaped polygon around c: n jittered angles, radii in
// [r0, r1].
std::vector<Vec2> starPolygon(Rng& rng, const Vec2& c, std::size_t n, double r0, double r1)
{
    std::vector<Vec2> p;
    p.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        const double a = 2.0 * std::numbers::pi * (static_cast<double>(i) + rng.uniform(0.1, 0.9)) /
                         static_cast<double>(n);
        const double r = rng.uniform(r0, r1);
        p.emplace_back(c.x() + r * std::cos(a), c.y() + r * std::sin(a));
    }
    return p;
}

RefineOptions sizeOptions(double h)
{
    RefineOptions options;
    options.size = [h](const Vec2&) { return h; };
    return options;
}

} // namespace

TEST_CASE("cdt: a square is two triangles", "[mesher][cdt]")
{
    CdtInput input;
    addPolygon(input, rectangle(0.0, 0.0, 1.0, 1.0));
    const auto mesh = triangulate(input);
    REQUIRE(mesh.has_value());
    CHECK(mesh->points.size() == 4);
    CHECK(mesh->elements.size() == 2);
    CHECK(mesh->constrained.size() == 4);
    CHECK(std::abs(meshArea(*mesh) - 1.0) < 1e-12);
    CHECK(allCounterclockwise(*mesh));
    CHECK(isConstrainedDelaunay(*mesh));
    CHECK(conforming(*mesh));
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK(mesh->inputPoint[i] == static_cast<std::int32_t>(i));
        CHECK(mesh->place[i].run == 0);
    }
    // The run order is kept: 0 -> 1 -> 2 -> 3 -> 0.
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK(mesh->constrained[i].a == static_cast<std::int32_t>(i));
        CHECK(mesh->constrained[i].b == static_cast<std::int32_t>((i + 1) % 4));
    }
}

TEST_CASE("cdt: the holes are removed", "[mesher][cdt]")
{
    CdtInput input;
    addPolygon(input, rectangle(0.0, 0.0, 10.0, 10.0));
    addPolygon(input, rectangle(1.0, 1.0, 3.0, 3.0));
    addPolygon(input, rectangle(5.0, 5.0, 8.0, 6.0));
    // A hole touching the border at a corner (NFR-022-04).
    addPolygon(input, {Vec2(10.0, 0.0), Vec2(9.0, 2.0), Vec2(8.0, 1.0)});
    const auto mesh = triangulate(input);
    REQUIRE(mesh.has_value());
    CHECK(std::abs(meshArea(*mesh) - (100.0 - 4.0 - 3.0 - 1.5)) < 1e-9);
    CHECK(mesh->points.size() == 14); // the shared corner once
    for (std::size_t t = 0; t < mesh->elements.size(); ++t) {
        const Vec2 g = centroid(*mesh, t);
        CHECK_FALSE((g.x() > 1.0 && g.x() < 3.0 && g.y() > 1.0 && g.y() < 3.0));
        CHECK_FALSE((g.x() > 5.0 && g.x() < 8.0 && g.y() > 5.0 && g.y() < 6.0));
    }
    CHECK(isConstrainedDelaunay(*mesh));
    CHECK(conforming(*mesh));
}

TEST_CASE("cdt: a bar inside is kept and does not cut", "[mesher][cdt]")
{
    CdtInput input;
    addPolygon(input, rectangle(0.0, 0.0, 10.0, 10.0));
    input.points.emplace_back(2.0, 5.2);
    input.points.emplace_back(5.0, 4.9);
    input.points.emplace_back(8.0, 5.1);
    CdtRun bar;
    bar.points = {4, 5, 6};
    bar.loop = false;
    input.runs.push_back(bar);
    // A free point inside (REQ-022-13).
    input.points.emplace_back(3.0, 8.0);
    const auto mesh = triangulate(input);
    REQUIRE(mesh.has_value());
    CHECK(std::abs(meshArea(*mesh) - 100.0) < 1e-9);
    CHECK(mesh->constrained.size() == 6);
    CHECK(hasEdge(*mesh, 4, 5));
    CHECK(hasEdge(*mesh, 5, 6));
    CHECK(mesh->constrained[4].run == 1);
    CHECK(mesh->place[7].run == -1);
    bool freeUsed = false;
    for (const auto& e : mesh->elements) {
        freeUsed = freeUsed || e[0] == 7 || e[1] == 7 || e[2] == 7;
    }
    CHECK(freeUsed);
    CHECK(isConstrainedDelaunay(*mesh));
}

TEST_CASE("cdt: a point on a segment splits it", "[mesher][cdt]")
{
    CdtInput input;
    addPolygon(input, rectangle(0.0, 0.0, 10.0, 10.0));
    input.runs[0].at = {0.0, 1.0, 2.0, 3.0};
    input.runs[0].atEnd = 4.0;
    input.points.emplace_back(2.5, 0.0); // on the first side, in no run
    input.points.emplace_back(0.0, 2.5); // on the last side
    const auto mesh = triangulate(input);
    REQUIRE(mesh.has_value());
    REQUIRE(mesh->constrained.size() == 6);
    CHECK(mesh->constrained[0].a == 0);
    CHECK(mesh->constrained[0].b == 4);
    CHECK(mesh->constrained[1].a == 4);
    CHECK(mesh->constrained[1].b == 1);
    CHECK(std::abs(mesh->constrained[0].atB - 0.25) < 1e-12);
    CHECK(mesh->place[4].run == 0);
    CHECK(std::abs(mesh->place[4].at - 0.25) < 1e-12);
    CHECK(mesh->constrained[5].a == 5);
    CHECK(mesh->constrained[5].b == 0);
    CHECK(std::abs(mesh->place[5].at - 3.75) < 1e-12);
    CHECK(isConstrainedDelaunay(*mesh));
    CHECK(conforming(*mesh));
}

TEST_CASE("cdt: collinear and duplicate points", "[mesher][cdt]")
{
    SECTION("many points along a side")
    {
        CdtInput input;
        std::vector<Vec2> p;
        for (int i = 0; i <= 50; ++i) {
            p.emplace_back(0.2 * i, 0.0);
        }
        p.emplace_back(10.0, 0.001);
        for (int i = 50; i >= 0; --i) {
            p.emplace_back(0.2 * i, 0.002);
        }
        addPolygon(input, p);
        const auto mesh = triangulate(input);
        REQUIRE(mesh.has_value());
        CHECK(std::abs(meshArea(*mesh) - polygonArea(p)) < 1e-12);
        CHECK(isConstrainedDelaunay(*mesh));
        CHECK(conforming(*mesh));
    }
    SECTION("points closer than the tolerance are one")
    {
        CdtInput input;
        addPolygon(input, rectangle(0.0, 0.0, 1.0, 1.0));
        input.points.emplace_back(1.0 + 1e-12, 1.0);
        input.runs[0].points = {0, 1, 4, 3};
        const auto mesh = triangulate(input);
        REQUIRE(mesh.has_value());
        CHECK(mesh->points.size() == 4);
        CHECK(mesh->inputPoint[2] == 2);
        CHECK(mesh->elements.size() == 2);
    }
    SECTION("all collinear is degenerate")
    {
        CdtInput input;
        addPolygon(input, {Vec2(0.0, 0.0), Vec2(1.0, 0.0), Vec2(2.0, 0.0)});
        const auto mesh = triangulate(input);
        REQUIRE_FALSE(mesh.has_value());
        CHECK(mesh.error() == CdtError::Degenerate);
    }
    SECTION("fewer than three points is degenerate")
    {
        CdtInput input;
        input.points = {Vec2(0.0, 0.0), Vec2(1.0, 0.0)};
        CHECK_FALSE(triangulate(input).has_value());
    }
}

TEST_CASE("cdt: cocircular points of a lattice", "[mesher][cdt]")
{
    CdtInput input;
    addPolygon(input, rectangle(0.0, 0.0, 10.0, 10.0));
    for (int i = 0; i <= 10; ++i) {
        for (int j = 0; j <= 10; ++j) {
            input.points.emplace_back(i, j); // the corners again, merged
        }
    }
    const auto mesh = triangulate(input);
    REQUIRE(mesh.has_value());
    CHECK(mesh->points.size() == 121);
    CHECK(mesh->elements.size() == 200);
    CHECK(std::abs(meshArea(*mesh) - 100.0) < 1e-9);
    CHECK(isConstrainedDelaunay(*mesh));
    CHECK(conforming(*mesh));
}

TEST_CASE("cdt: crossing runs are an error", "[mesher][cdt]")
{
    CdtInput input;
    addPolygon(input, rectangle(0.0, 0.0, 10.0, 10.0));
    input.points.emplace_back(1.0, 5.0);
    input.points.emplace_back(9.0, 5.0);
    input.points.emplace_back(5.0, 1.0);
    input.points.emplace_back(5.0, 9.0);
    CdtRun a;
    a.points = {4, 5};
    a.loop = false;
    CdtRun b = a;
    b.points = {6, 7};
    input.runs.push_back(a);
    input.runs.push_back(b);
    const auto mesh = triangulate(input);
    REQUIRE_FALSE(mesh.has_value());
    CHECK(mesh.error() == CdtError::CrossingConstraints);
}

TEST_CASE("cdt: thousands of random polygons with holes", "[mesher][cdt]")
{
    Rng rng(20221);
    for (int trial = 0; trial < 2000; ++trial) {
        CdtInput input;
        const auto outer = starPolygon(rng, Vec2(0.0, 0.0), 3 + trial % 40, 0.5, 1.0);
        addPolygon(input, outer);
        double area = polygonArea(outer);
        std::size_t segments = outer.size();
        // The outer sides stay farther than 0.38 from the centre with 8
        // points or more.
        if (outer.size() >= 8 && trial % 3 != 0) {
            const auto hole = starPolygon(rng, Vec2(0.02, -0.01), 3 + trial % 11, 0.05, 0.3);
            addPolygon(input, hole);
            area -= polygonArea(hole);
            segments += hole.size();
        }
        for (int k = 0; k < trial % 7; ++k) {
            const double a = rng.uniform(0.0, 2.0 * std::numbers::pi);
            const double r = rng.uniform(0.0, 0.36);
            input.points.emplace_back(r * std::cos(a), r * std::sin(a));
        }
        const auto mesh = triangulate(input);
        REQUIRE(mesh.has_value());
        REQUIRE(std::abs(meshArea(*mesh) - area) < 1e-12);
        REQUIRE(mesh->constrained.size() == segments);
        REQUIRE(allCounterclockwise(*mesh));
        REQUIRE(isConstrainedDelaunay(*mesh));
        REQUIRE(conforming(*mesh));
    }
}

TEST_CASE("cdt: random polygons refined", "[mesher][cdt]")
{
    Rng rng(5023);
    for (int trial = 0; trial < 300; ++trial) {
        CdtInput input;
        const auto outer = starPolygon(rng, Vec2(0.0, 0.0), 3 + trial % 30, 0.5, 1.0);
        addPolygon(input, outer);
        double area = polygonArea(outer);
        if (outer.size() >= 8 && trial % 2 == 0) {
            const auto hole = starPolygon(rng, Vec2(0.0, 0.01), 3 + trial % 9, 0.05, 0.3);
            addPolygon(input, hole);
            area -= polygonArea(hole);
        }
        const double h = rng.uniform(0.03, 0.3);
        const RefineOptions options = sizeOptions(h);
        const auto mesh = triangulate(input, &options);
        REQUIRE(mesh.has_value());
        REQUIRE(std::abs(meshArea(*mesh) - area) < 1e-9);
        REQUIRE(isConstrainedDelaunay(*mesh));
        REQUIRE(conforming(*mesh));
        for (std::size_t t = 0; t < mesh->elements.size(); ++t) {
            REQUIRE(circumradius(*mesh, t) <= 1.15 * h / std::numbers::sqrt3 * (1.0 + 1e-9));
        }
    }
}

TEST_CASE("cdt: the refinement reaches the angle and the size", "[mesher][cdt]")
{
    CdtInput input;
    addPolygon(input, rectangle(0.0, 0.0, 10.0, 6.0));
    addPolygon(input, {Vec2(3.0, 2.0), Vec2(4.0, 2.5), Vec2(3.2, 3.7)});
    const double h = 0.7;
    const RefineOptions options = sizeOptions(h);
    const auto mesh = triangulate(input, &options);
    REQUIRE(mesh.has_value());
    CHECK(std::abs(meshArea(*mesh) -
                   (60.0 - polygonArea({Vec2(3.0, 2.0), Vec2(4.0, 2.5), Vec2(3.2, 3.7)}))) < 1e-9);
    CHECK(isConstrainedDelaunay(*mesh));
    CHECK(conforming(*mesh));
    double worst = 180.0;
    double biggest = 0.0;
    for (std::size_t t = 0; t < mesh->elements.size(); ++t) {
        worst = std::min(worst, minAngle(*mesh, t));
        biggest = std::max(biggest, circumradius(*mesh, t));
    }
    CHECK(worst >= kMinAngle - 1e-6);
    CHECK(biggest <= 1.15 * h / std::numbers::sqrt3 * (1.0 + 1e-9));
    // The new points of the runs lie on their sides.
    for (std::size_t i = 0; i < mesh->points.size(); ++i) {
        if (mesh->inputPoint[i] < 0 && mesh->place[i].run == 0) {
            const Vec2& p = mesh->points[i];
            const double d = std::min({p.x(), p.y(), 10.0 - p.x(), 6.0 - p.y()});
            CHECK(std::abs(d) < 1e-12);
        }
    }
    // Deterministic.
    const auto again = triangulate(input, &options);
    REQUIRE(again.has_value());
    CHECK(again->points == mesh->points);
    CHECK(again->elements == mesh->elements);
}

TEST_CASE("cdt: the new points of a circle lie on it", "[mesher][cdt]")
{
    constexpr double kRadius = 5.0;
    constexpr int kCount = 12;
    CdtInput input;
    CdtRun circle;
    for (int i = 0; i < kCount; ++i) {
        const double a = 2.0 * std::numbers::pi * i / kCount;
        input.points.emplace_back(kRadius * std::cos(a), kRadius * std::sin(a));
        circle.points.push_back(i);
        circle.at.push_back(a);
    }
    circle.closed = true;
    circle.atEnd = 2.0 * std::numbers::pi;
    circle.curve = [](double a) { return Vec2(kRadius * std::cos(a), kRadius * std::sin(a)); };
    input.runs.push_back(circle);
    const RefineOptions options = sizeOptions(0.6);
    const auto mesh = triangulate(input, &options);
    REQUIRE(mesh.has_value());
    std::size_t onCircle = 0;
    for (std::size_t i = 0; i < mesh->points.size(); ++i) {
        if (mesh->place[i].run == 0) {
            ++onCircle;
            const Vec2& p = mesh->points[i];
            CHECK(std::abs(p.norm() - kRadius) < 1e-9);
            const Vec2 q(kRadius * std::cos(mesh->place[i].at),
                         kRadius * std::sin(mesh->place[i].at));
            CHECK((p - q).norm() < 1e-9);
        }
    }
    CHECK(onCircle > 40);
    CHECK(mesh->constrained.size() == onCircle);
    double worst = 180.0;
    for (std::size_t t = 0; t < mesh->elements.size(); ++t) {
        worst = std::min(worst, minAngle(*mesh, t));
    }
    CHECK(worst >= kMinAngle - 1e-6);
    CHECK(isConstrainedDelaunay(*mesh));
    CHECK(conforming(*mesh));
    // The edges of the circle in run order, each starting where the last ended.
    for (std::size_t i = 0; i < mesh->constrained.size(); ++i) {
        const auto& e = mesh->constrained[i];
        CHECK(e.b == mesh->constrained[(i + 1) % mesh->constrained.size()].a);
        CHECK(e.atB > e.atA);
    }
}

TEST_CASE("cdt: small corners end the refinement", "[mesher][cdt]")
{
    for (const double degrees : {10.0, 1.0}) {
        const double a = degrees / kDeg;
        CdtInput input;
        addPolygon(input,
                   {Vec2(0.0, 0.0), Vec2(10.0, 0.0), Vec2(10.0 * std::cos(a), 10.0 * std::sin(a))});
        const RefineOptions options = sizeOptions(1.0);
        const auto mesh = triangulate(input, &options);
        REQUIRE(mesh.has_value());
        CHECK(mesh->points.size() < 5000);
        CHECK(isConstrainedDelaunay(*mesh));
        CHECK(conforming(*mesh));
        // Only near the small corner may an angle stay under 20.7 degrees.
        for (std::size_t t = 0; t < mesh->elements.size(); ++t) {
            if (minAngle(*mesh, t) < kMinAngle - 1e-6) {
                CHECK(centroid(*mesh, t).norm() < 6.0);
            }
        }
    }
}

TEST_CASE("cdt: a nearly null side ends the refinement", "[mesher][cdt]")
{
    for (const double d : {1e-3, 1e-7}) {
        CdtInput input;
        addPolygon(input, {Vec2(0.0, 0.0), Vec2(1.0, 0.0), Vec2(1.0, 1.0), Vec2(0.5, 1.0),
                           Vec2(0.5 - d, 1.0), Vec2(0.0, 1.0)});
        const RefineOptions options = sizeOptions(0.1);
        const auto mesh = triangulate(input, &options);
        REQUIRE(mesh.has_value());
        CHECK(mesh->points.size() < 1000);
        CHECK(std::abs(meshArea(*mesh) - 1.0) < 1e-12);
        CHECK(isConstrainedDelaunay(*mesh));
        CHECK(conforming(*mesh));
    }
}

TEST_CASE("cdt: a frozen run gets no new point", "[mesher][cdt]")
{
    // The bottom side is shared with another region: already divided,
    // frozen (ADR 0021).
    CdtInput input;
    CdtRun bottom;
    for (std::int32_t i = 0; i <= 10; ++i) {
        input.points.emplace_back(i, 0.0);
        bottom.points.push_back(i);
    }
    bottom.frozen = true;
    input.points.emplace_back(10.0, 4.0);
    input.points.emplace_back(0.0, 4.0);
    input.runs.push_back(bottom);
    for (const auto& [a, b] : {std::pair{10, 11}, std::pair{11, 12}, std::pair{12, 0}}) {
        CdtRun side;
        side.points = {a, b};
        input.runs.push_back(side);
    }
    const RefineOptions options = sizeOptions(0.8);
    const auto mesh = triangulate(input, &options);
    REQUIRE(mesh.has_value());
    std::size_t bottomEdges = 0;
    std::size_t topEdges = 0;
    for (const auto& e : mesh->constrained) {
        bottomEdges += e.run == 0 ? 1 : 0;
        topEdges += e.run == 2 ? 1 : 0;
    }
    CHECK(bottomEdges == 10);
    CHECK(topEdges > 10);
    CHECK(std::abs(meshArea(*mesh) - 40.0) < 1e-9);
    CHECK(isConstrainedDelaunay(*mesh));
    CHECK(conforming(*mesh));
    // Away from the frozen side the angles are reached (REQ-022-05).
    for (std::size_t t = 0; t < mesh->elements.size(); ++t) {
        const auto c = corners(*mesh, t);
        const bool touchesBottom = c[0].y() == 0.0 || c[1].y() == 0.0 || c[2].y() == 0.0;
        if (!touchesBottom) {
            CHECK(minAngle(*mesh, t) >= kMinAngle - 1e-6);
        }
    }
}

TEST_CASE("cdt: a bar is refined and kept", "[mesher][cdt]")
{
    CdtInput input;
    addPolygon(input, rectangle(0.0, 0.0, 10.0, 10.0));
    input.points.emplace_back(2.0, 3.0);
    input.points.emplace_back(8.0, 7.0);
    CdtRun bar;
    bar.points = {4, 5};
    bar.loop = false;
    input.runs.push_back(bar);
    const RefineOptions options = sizeOptions(1.0);
    const auto mesh = triangulate(input, &options);
    REQUIRE(mesh.has_value());
    std::size_t pieces = 0;
    for (const auto& e : mesh->constrained) {
        pieces += e.run == 1 ? 1 : 0;
    }
    CHECK(pieces > 4);
    CHECK(std::abs(meshArea(*mesh) - 100.0) < 1e-9);
    CHECK(isConstrainedDelaunay(*mesh));
    CHECK(conforming(*mesh));
}

TEST_CASE("cdt: the limits of the refinement", "[mesher][cdt]")
{
    CdtInput input;
    addPolygon(input, rectangle(0.0, 0.0, 1.0, 1.0));
    SECTION("too many points")
    {
        RefineOptions options = sizeOptions(0.01);
        options.maxPoints = 100;
        const auto mesh = triangulate(input, &options);
        REQUIRE_FALSE(mesh.has_value());
        CHECK(mesh.error() == CdtError::TooManyPoints);
    }
    SECTION("cancelled")
    {
        // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
        std::stop_source source;
        RefineOptions options = sizeOptions(0.001);
        options.stop = source.get_token();
        source.request_stop();
        const auto mesh = triangulate(input, &options);
        REQUIRE_FALSE(mesh.has_value());
        CHECK(mesh.error() == CdtError::Cancelled);
    }
    SECTION("no size: only the angles")
    {
        const RefineOptions options;
        const auto mesh = triangulate(input, &options);
        REQUIRE(mesh.has_value());
        CHECK(mesh->elements.size() == 2);
    }
}

// Feature 027, T08 (design §5.5 step 3): the refinement in a metric
// (REQ-027-14, 15).

namespace {

using Matrix2 = Eigen::Matrix2d;

// The least angle, in degrees, of triangle t mapped by `map`.
double mappedMinAngle(const PlanarMesh& mesh, std::size_t t, const Matrix2& map)
{
    const auto c = corners(mesh, t);
    const std::array<Vec2, 3> m{map * c[0], map * c[1], map * c[2]};
    double least = 180.0;
    for (std::size_t k = 0; k < 3; ++k) {
        const Vec2 u = m[(k + 1) % 3] - m[k];
        const Vec2 v = m[(k + 2) % 3] - m[k];
        least =
            std::min(least, kDeg * std::atan2(std::abs(u.x() * v.y() - u.y() * v.x()), u.dot(v)));
    }
    return least;
}

// The least angle in the metric of the centroid.
double metricMinAngle(const PlanarMesh& mesh, std::size_t t, const Matrix2& m)
{
    const auto c = corners(mesh, t);
    double least = 180.0;
    for (std::size_t k = 0; k < 3; ++k) {
        const Vec2 u = c[(k + 1) % 3] - c[k];
        const Vec2 v = c[(k + 2) % 3] - c[k];
        const double cross = std::sqrt(m.determinant()) * std::abs(u.x() * v.y() - u.y() * v.x());
        least = std::min(least, kDeg * std::atan2(cross, u.dot(m * v)));
    }
    return least;
}

} // namespace

TEST_CASE("cdt: a constant metric meshes the affinely mapped domain", "[mesher][cdt][metric]")
{
    // A maps the plate with a hole to a sheared, stretched one whose corners
    // stay at or above 60 degrees.
    Matrix2 map;
    map << 2.0, 0.3, 0.0, 1.0;
    const Matrix2 metric = map.transpose() * map;
    const std::vector<Vec2> outer = rectangle(0.0, 0.0, 5.0, 8.0);
    const std::vector<Vec2> hole{Vec2(2.0, 3.0), Vec2(3.0, 3.5), Vec2(2.4, 4.7)};
    CdtInput input;
    addPolygon(input, outer);
    addPolygon(input, hole);
    const double h = 0.6;
    RefineOptions options = sizeOptions(h);
    options.metric = [metric](const Vec2&) { return metric; };
    const auto mesh = triangulate(input, &options);
    REQUIRE(mesh.has_value());
    CHECK(conforming(*mesh));
    CHECK(allCounterclockwise(*mesh));
    CHECK(std::abs(meshArea(*mesh) - (40.0 - polygonArea(hole))) < 1e-9);
    // The input points keep their coordinates.
    for (std::size_t i = 0; i < mesh->points.size(); ++i) {
        if (mesh->inputPoint[i] >= 0) {
            CHECK(mesh->points[i] == input.points[ix(mesh->inputPoint[i])]);
        }
    }

    // The same domain mapped by A, meshed without a metric.
    CdtInput mapped;
    std::vector<Vec2> outerMapped;
    std::vector<Vec2> holeMapped;
    outerMapped.reserve(outer.size());
    holeMapped.reserve(hole.size());
    for (const Vec2& p : outer) {
        outerMapped.emplace_back(map * p);
    }
    for (const Vec2& p : hole) {
        holeMapped.emplace_back(map * p);
    }
    addPolygon(mapped, outerMapped);
    addPolygon(mapped, holeMapped);
    const RefineOptions plain = sizeOptions(h);
    const auto reference = triangulate(mapped, &plain);
    REQUIRE(reference.has_value());

    double worst = 180.0;
    double biggest = 0.0;
    for (std::size_t t = 0; t < mesh->elements.size(); ++t) {
        worst = std::min(worst, mappedMinAngle(*mesh, t, map));
        const auto c = corners(*mesh, t);
        const Vec2 a = map * c[0];
        const Vec2 b = map * c[1];
        const Vec2 d = map * c[2];
        const double r = (b - d).norm() * (a - d).norm() * (a - b).norm() /
                         (2.0 * std::abs((b - a).x() * (d - a).y() - (b - a).y() * (d - a).x()));
        biggest = std::max(biggest, r);
    }
    double referenceWorst = 180.0;
    for (std::size_t t = 0; t < reference->elements.size(); ++t) {
        referenceWorst = std::min(referenceWorst, minAngle(*reference, t));
    }
    CHECK(worst >= kMinAngle - 1e-6);
    CHECK(biggest <= 1.15 * h / std::numbers::sqrt3 * (1.0 + 1e-6));
    CHECK(referenceWorst >= kMinAngle - 1e-6);
    // The same mesh up to rounding: the counts agree.
    const auto count = static_cast<double>(mesh->elements.size());
    const auto referenceCount = static_cast<double>(reference->elements.size());
    CHECK(std::abs(count - referenceCount) <= 0.02 * referenceCount);
}

TEST_CASE("cdt: a varying metric", "[mesher][cdt][metric]")
{
    // The metric of the surface z = x^2 / 4 over a rectangle: E = 1 + x^2 / 4.
    const auto metricOf = [](const Vec2& p) {
        Matrix2 m;
        m << 1.0 + (0.25 * p.x() * p.x()), 0.0, 0.0, 1.0;
        return m;
    };
    CdtInput input;
    addPolygon(input, rectangle(0.0, 0.0, 4.0, 3.0));
    RefineOptions options = sizeOptions(0.25);
    options.metric = metricOf;
    const auto mesh = triangulate(input, &options);
    REQUIRE(mesh.has_value());
    CHECK(conforming(*mesh));
    CHECK(allCounterclockwise(*mesh));
    CHECK(std::abs(meshArea(*mesh) - 12.0) < 1e-9);
    std::size_t good = 0;
    double biggest = 0.0;
    for (std::size_t t = 0; t < mesh->elements.size(); ++t) {
        const Matrix2 m = metricOf(centroid(*mesh, t));
        good += metricMinAngle(*mesh, t, m) >= 20.0 ? 1 : 0;
        const auto c = corners(*mesh, t);
        for (std::size_t k = 0; k < 3; ++k) {
            const Vec2 e = c[(k + 1) % 3] - c[k];
            biggest = std::max(biggest, std::sqrt(e.dot(m * e)));
        }
    }
    // Most triangles are good in the metric: the rest is for the caller's
    // flips (design §5.5 step 4); no edge is longer than about twice h.
    CHECK(static_cast<double>(good) >= 0.9 * static_cast<double>(mesh->elements.size()));
    CHECK(biggest <= 2.0 * 0.25);
    // Deterministic.
    const auto again = triangulate(input, &options);
    REQUIRE(again.has_value());
    CHECK(again->points == mesh->points);
    CHECK(again->elements == mesh->elements);
}

TEST_CASE("cdt: a degenerate run is a pole", "[mesher][cdt][metric]")
{
    // A cone in its parameters: the top side (y = 1) is the apex, where the
    // metric loses its x direction.
    const auto metricOf = [](const Vec2& p) {
        const double r = std::max(1.0 - p.y(), 1e-6);
        Matrix2 m;
        m << r * r, 0.0, 0.0, 1.0;
        return m;
    };
    CdtInput input;
    for (int i = 0; i <= 8; ++i) {
        input.points.emplace_back(i * 0.75, 0.0); // the base, 0 .. 6
    }
    const std::int32_t right = 9;
    input.points.emplace_back(6.0, 1.0);
    for (int i = 1; i < 6; ++i) {
        input.points.emplace_back(6.0 - i, 1.0); // the apex, 5 .. 1
    }
    input.points.emplace_back(0.0, 1.0);
    CdtRun base;
    for (std::int32_t i = 0; i <= 8; ++i) {
        base.points.push_back(i);
    }
    base.frozen = true;
    CdtRun side1;
    side1.points = {8, right};
    CdtRun apex;
    for (std::int32_t i = right; i <= right + 6; ++i) {
        apex.points.push_back(i);
    }
    apex.frozen = true;
    apex.degenerate = true;
    CdtRun side2;
    side2.points = {right + 6, 0};
    input.runs = {base, side1, apex, side2};
    RefineOptions options = sizeOptions(0.2);
    options.metric = metricOf;
    const auto mesh = triangulate(input, &options);
    REQUIRE(mesh.has_value());
    CHECK(conforming(*mesh));
    CHECK(allCounterclockwise(*mesh));
    CHECK(std::abs(meshArea(*mesh) - 6.0) < 1e-9);
    // No new point on the apex, and the refinement stops near it.
    for (std::size_t i = 0; i < mesh->points.size(); ++i) {
        if (mesh->inputPoint[i] < 0) {
            CHECK(mesh->place[i].run != 2);
            CHECK(mesh->points[i].y() < 1.0);
        }
    }
    CHECK(mesh->points.size() < 2000);
}
