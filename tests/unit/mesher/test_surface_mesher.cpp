// Feature 027, T12 (design §5.4 to §5.8): meshSurfaces over analytic
// shells: a box skin (one shell, and six shells sharing edges), a cylinder
// with its seam, a bar inside a face, a face equal to the face of a swept
// solid, an item that cannot be meshed, the cancellation and the threads.

#include "surface_test_shapes.hpp"

#include <fem/core/element_type.hpp>
#include <fem/mesher/surface_mesher.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <stop_token>
#include <utility>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using fem::core::ElementType;
using fem::geom::EntityId;
using fem::geom::RegionElement;
using fem::geom::RegionMethod;
using fem::geom::ShellTopology;
using fem::geom::Vec3;
using fem::mesher::MeshProgress;
using fem::mesher::meshSurfaces;
using fem::mesher::SurfaceFailure;
using fem::mesher::SurfaceFixed;
using fem::mesher::SurfaceItem;
using fem::mesher::SurfaceMesh;
using fem::mesher::SurfaceOptions;
using fem::mesher::SurfaceWarning;
using fem::mesher::SweptFace;

constexpr double kTol = 1e-7;

SurfaceItem item(std::uint64_t id, const ShellTopology& shell, double size,
                 RegionElement element = RegionElement::Tri)
{
    return {.id = EntityId{id}, .shell = &shell, .size = size, .element = element};
}

SurfaceMesh meshed(const std::vector<SurfaceItem>& items, const SurfaceFixed& fixed = {},
                   int threads = 0)
{
    auto out = meshSurfaces(items, fixed, SurfaceOptions{.tolerance = kTol, .threads = threads});
    REQUIRE(out.has_value());
    return std::move(*out);
}

Vec3 nodeAt(const SurfaceMesh& m, const SurfaceFixed& fixed, std::int32_t n)
{
    const auto k = static_cast<std::size_t>(n);
    return k < fixed.nodes.size() ? fixed.nodes[k] : m.nodes[k - fixed.nodes.size()];
}

std::vector<Vec3> corners(const SurfaceMesh& m, const SurfaceFixed& fixed, std::size_t e)
{
    std::vector<Vec3> out;
    for (std::size_t k = m.offsets[e]; k < m.offsets[e + 1]; ++k) {
        out.push_back(nodeAt(m, fixed, m.connectivity[k]));
    }
    return out;
}

double area(const SurfaceMesh& m, const SurfaceFixed& fixed = {})
{
    double a = 0.0;
    for (std::size_t e = 0; e < m.types.size(); ++e) {
        const std::vector<Vec3> c = corners(m, fixed, e);
        for (std::size_t k = 1; k + 1 < c.size(); ++k) {
            a += 0.5 * (c[k] - c[0]).cross(c[k + 1] - c[0]).norm();
        }
    }
    return a;
}

// The element edges and how many elements use each.
std::map<std::pair<std::int32_t, std::int32_t>, int> edgeUses(const SurfaceMesh& m)
{
    std::map<std::pair<std::int32_t, std::int32_t>, int> uses;
    for (std::size_t e = 0; e < m.types.size(); ++e) {
        const std::size_t n = m.offsets[e + 1] - m.offsets[e];
        for (std::size_t k = 0; k < n; ++k) {
            const std::int32_t a = m.connectivity[m.offsets[e] + k];
            const std::int32_t b = m.connectivity[m.offsets[e] + ((k + 1) % n)];
            ++uses[{std::min(a, b), std::max(a, b)}];
        }
    }
    return uses;
}

// NFR-027-03: a closed skin: every edge in two elements, every new node used.
void checkClosed(const SurfaceMesh& m, std::size_t fixedCount = 0)
{
    for (const auto& [edge, count] : edgeUses(m)) {
        CHECK(count == 2);
        CHECK(edge.first != edge.second);
    }
    const std::set<std::int32_t> used(m.connectivity.begin(), m.connectivity.end());
    for (std::size_t k = 0; k < m.nodes.size(); ++k) {
        CHECK(used.contains(static_cast<std::int32_t>(fixedCount + k)));
    }
}

double minAngle(const SurfaceMesh& m, const SurfaceFixed& fixed = {})
{
    double least = 180.0;
    for (std::size_t e = 0; e < m.types.size(); ++e) {
        const std::vector<Vec3> c = corners(m, fixed, e);
        for (std::size_t k = 0; k < c.size(); ++k) {
            const Vec3 a = c[(k + c.size() - 1) % c.size()] - c[k];
            const Vec3 b = c[(k + 1) % c.size()] - c[k];
            least = std::min(least,
                             std::atan2(a.cross(b).norm(), a.dot(b)) * 180.0 / surface_test::kPi);
        }
    }
    return least;
}

// The box skin with outward normals: the elements turn counterclockwise
// seen from outside, so the signed volume is positive.
double volume(const SurfaceMesh& m)
{
    double v = 0.0;
    for (std::size_t e = 0; e < m.types.size(); ++e) {
        const std::vector<Vec3> c = corners(m, {}, e);
        for (std::size_t k = 1; k + 1 < c.size(); ++k) {
            v += c[0].dot(c[k].cross(c[k + 1])) / 6.0;
        }
    }
    return v;
}

} // namespace

TEST_CASE("REQ-027-14, 22: the skin of a box in one shell", "[mesher][surface]")
{
    const ShellTopology box = surface_test::boxSkin(1, 2, 3);
    for (const RegionElement element : {RegionElement::Tri, RegionElement::Quad}) {
        const SurfaceMesh m = meshed({item(7, box, 0.4, element)});
        REQUIRE(m.leftOut.empty());
        REQUIRE(m.summaries.size() == 1);
        CHECK(m.summaries[0].id == EntityId{7});
        CHECK(m.faces.size() == 6);
        checkClosed(m);
        CHECK_THAT(area(m), WithinRel(22.0, 1e-9));
        CHECK_THAT(volume(m), WithinRel(6.0, 1e-9));
        const ElementType type =
            element == RegionElement::Tri ? ElementType::Tri3 : ElementType::Quad4;
        CHECK(static_cast<std::size_t>(
                  m.summaries[0].elementsByType[static_cast<std::size_t>(type)]) == m.types.size());
        CHECK(m.firstElement ==
              std::vector<std::int32_t>{0, static_cast<std::int32_t>(m.types.size())});
        if (element == RegionElement::Tri) {
            CHECK(minAngle(m) >= 20.0 - 1e-6);
        } else {
            CHECK(minAngle(m) >= 10.0);
        }
        CHECK_THAT(m.summaries[0].minAngle, WithinAbs(minAngle(m), 1e-6));
        // REQ-027-26: the worst scaled Jacobian, positive (no folded element).
        CHECK(m.summaries[0].minQuality > 0.0);
        CHECK(m.summaries[0].minQuality <= 1.0 + 1e-9);
    }
}

TEST_CASE("REQ-027-22: six shells sharing their edges are one skin", "[mesher][surface]")
{
    // The six faces of a box, each its own item, with different sizes.
    std::vector<ShellTopology> shells;
    {
        const ShellTopology box = surface_test::boxSkin(1, 1, 1);
        for (const auto& face : box.faces) {
            ShellTopology s;
            s.faces.push_back(face);
            s.edges = box.edges;
            for (auto& e : s.edges) {
                e.faces = {0};
            }
            // Keep only the edges of this face (others are unused but harmless).
            shells.push_back(std::move(s));
        }
    }
    std::vector<SurfaceItem> items;
    items.reserve(shells.size());
    for (std::size_t k = 0; k < shells.size(); ++k) {
        items.push_back(item(k + 1, shells[k], k % 2 == 0 ? 0.25 : 0.3));
    }
    const SurfaceMesh m = meshed(items);
    REQUIRE(m.leftOut.empty());
    CHECK(m.summaries.size() == 6);
    checkClosed(m);
    CHECK_THAT(area(m), WithinRel(6.0, 1e-9));
    CHECK(minAngle(m) >= 20.0 - 1e-6);
}

TEST_CASE("REQ-027-17: a cylinder has no seam in its mesh", "[mesher][surface]")
{
    const ShellTopology c = surface_test::cylinder(1.0, 2.0);
    const SurfaceMesh m = meshed({item(1, c, 0.3)});
    REQUIRE(m.leftOut.empty());
    int border = 0;
    for (const auto& [edge, count] : edgeUses(m)) {
        CHECK(count <= 2);
        if (count == 1) {
            ++border;
            // Only on the two circles.
            const Vec3 a = m.nodes[static_cast<std::size_t>(edge.first)];
            const Vec3 b = m.nodes[static_cast<std::size_t>(edge.second)];
            CHECK((std::abs(a.z()) < 1e-9 || std::abs(a.z() - 2.0) < 1e-9));
            CHECK(std::abs(a.z() - b.z()) < 1e-9);
        }
    }
    CHECK(border >= 2 * 21); // 2 pi / 0.3
    for (const Vec3& p : m.nodes) {
        CHECK(std::abs(std::hypot(p.x(), p.y()) - 1.0) < 1e-6);
    }
    CHECK_THAT(area(m), WithinRel(4.0 * surface_test::kPi, 0.02));
}

TEST_CASE("REQ-027-23: a bar inside a face is a chain of mesh edges", "[mesher][surface]")
{
    const ShellTopology a = surface_test::rectangle(0, 0, 2, 1);
    SurfaceFixed fixed;
    for (int k = 0; k <= 4; ++k) {
        fixed.nodes.emplace_back(0.5 + (0.25 * k), 0.4 + (0.05 * k), 0.0);
    }
    fixed.bars.push_back({0, 1, 2, 3, 4});
    fixed.barEntities.push_back(EntityId{99});
    // A bar that runs from the face out of it: told.
    fixed.nodes.emplace_back(1.5, 0.8, 0.0);
    fixed.nodes.emplace_back(1.5, 0.8, 1.0);
    fixed.bars.push_back({5, 6});
    fixed.barEntities.push_back(EntityId{100});
    const SurfaceMesh m = meshed({item(1, a, 0.2)}, fixed);
    REQUIRE(m.leftOut.empty());
    const auto uses = edgeUses(m);
    for (int k = 0; k < 4; ++k) {
        CHECK(uses.contains({k, k + 1}));
    }
    CHECK_THAT(area(m, fixed), WithinRel(2.0, 1e-9));
    REQUIRE(m.warnings.size() == 1);
    CHECK(m.warnings[0].kind == SurfaceWarning::Kind::BarCrossing);
    CHECK(m.warnings[0].first == EntityId{1});
    CHECK(m.warnings[0].second == EntityId{100});
}

TEST_CASE("REQ-027-23: a bar on an edge shares its nodes", "[mesher][surface]")
{
    const ShellTopology a = surface_test::rectangle(0, 0, 2, 1);
    SurfaceFixed fixed;
    for (int k = 0; k <= 3; ++k) {
        fixed.nodes.emplace_back(0.5 * k, 0.0, 0.0);
    }
    fixed.bars.push_back({0, 1, 2, 3});
    const SurfaceMesh m = meshed({item(1, a, 0.2)}, fixed);
    REQUIRE(m.leftOut.empty());
    CHECK(m.warnings.empty());
    const auto uses = edgeUses(m);
    for (int k = 0; k < 3; ++k) {
        CHECK(uses.contains({k, k + 1}));
    }
}

TEST_CASE("REQ-027-24: a face equal to a swept face takes its mesh", "[mesher][surface]")
{
    // The swept solid's face: the unit square at z = 0, 3 x 3 quads.
    const ShellTopology solidFace = surface_test::rectangle(0, 0, 1, 1);
    SurfaceFixed fixed;
    for (int j = 0; j <= 3; ++j) {
        for (int i = 0; i <= 3; ++i) {
            fixed.nodes.emplace_back(i / 3.0, j / 3.0, 0.0);
        }
    }
    SweptFace swept{.solid = EntityId{50},
                    .index = 0,
                    .face = &solidFace.faces[0],
                    .edges = solidFace.edges,
                    .elements = {}};
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            const std::int32_t n = (4 * j) + i;
            // Outward of the solid below: clockwise seen from +z.
            swept.elements.push_back({n, n + 4, n + 5, n + 1});
        }
    }
    fixed.sweptFaces.push_back(swept);
    const ShellTopology same = surface_test::rectangle(0, 0, 1, 1);
    const ShellTopology next = surface_test::rectangle(1, 0, 2, 1);
    const SurfaceMesh m = meshed({item(1, same, 0.1), item(2, next, 0.1)}, fixed);
    REQUIRE(m.leftOut.empty());
    REQUIRE(m.summaries.size() == 2);
    CHECK(m.summaries[0].sweptFaces == 1);
    CHECK(m.summaries[0].elementsByType[static_cast<std::size_t>(ElementType::Quad4)] == 9);
    for (auto e = static_cast<std::size_t>(m.firstElement[0]);
         e < static_cast<std::size_t>(m.firstElement[1]); ++e) {
        CHECK(m.types[e] == ElementType::Quad4);
        const std::vector<Vec3> c = corners(m, fixed, e);
        // Turned to the normal of the surface's face (+z).
        CHECK((c[1] - c[0]).cross(c[3] - c[0]).z() > 0.0);
        for (std::size_t k = m.offsets[e]; k < m.offsets[e + 1]; ++k) {
            CHECK(m.connectivity[k] < 16);
        }
    }
    // The neighbour takes the four nodes of the common edge.
    const auto uses = edgeUses(m);
    for (int j = 0; j < 3; ++j) {
        const std::int32_t a = (4 * j) + 3;
        CHECK(uses.at({a, a + 4}) == 2);
    }
    CHECK_THAT(area(m, fixed), WithinRel(2.0, 1e-9));
    // A face that is only part of the swept one does not take it.
    const ShellTopology part = surface_test::rectangle(0, 0, 0.5, 1);
    const SurfaceMesh p = meshed({item(3, part, 0.1)}, fixed);
    CHECK(p.summaries[0].sweptFaces == 0);
}

TEST_CASE("REQ-027-20: an item that cannot be meshed is left out", "[mesher][surface]")
{
    ShellTopology broken = surface_test::rectangle(0, 0, 1, 1);
    broken.faces[0].loops.clear(); // no border
    const ShellTopology good = surface_test::rectangle(2, 0, 3, 1);
    const ShellTopology empty;
    const SurfaceMesh m = meshed({item(1, broken, 0.2), item(2, good, 0.2), item(3, empty, 0.2)});
    REQUIRE(m.leftOut.size() == 2);
    CHECK(m.leftOut[0].id == EntityId{1});
    CHECK(m.leftOut[0].face == 0);
    CHECK(m.leftOut[1].id == EntityId{3});
    CHECK(m.leftOut[1].reason == SurfaceFailure::Empty);
    REQUIRE(m.summaries.size() == 1);
    CHECK(m.summaries[0].id == EntityId{2});
    CHECK(m.firstElement.size() == 4);
    CHECK(m.firstElement[0] == m.firstElement[1]);
    CHECK_THAT(area(m), WithinRel(1.0, 1e-9));
    // No node left alone (the edges of item 1).
    const std::set<std::int32_t> used(m.connectivity.begin(), m.connectivity.end());
    CHECK(used.size() == m.nodes.size());
}

TEST_CASE("REQ-027-12: without a size, 1/20 of the diagonal", "[mesher][surface]")
{
    const ShellTopology a = surface_test::rectangle(0, 0, 4, 3);
    const SurfaceMesh m = meshed({item(1, a, 0.0)});
    REQUIRE(m.summaries.size() == 1);
    // h = 0.25: about 2 (4 x 3) / (0.25^2 sqrt 3 / 2) triangles.
    CHECK(m.types.size() > 300);
    CHECK(m.types.size() < 600);
}

TEST_CASE("REQ-027-16: finer where the face curves more", "[mesher][surface]")
{
    const ShellTopology c = surface_test::cylinder(0.2, 1.0);
    const SurfaceMesh m = meshed({item(1, c, 1.0)});
    REQUIRE(m.summaries.size() == 1);
    // R pi / 8 ~ 0.0785: at least 16 elements around.
    int border = 0;
    for (const auto& [edge, count] : edgeUses(m)) {
        border += count == 1 ? 1 : 0;
    }
    CHECK(border >= 32);
}

TEST_CASE("REQ-027-21: cancelled, and the same with any number of threads", "[mesher][surface]")
{
    const ShellTopology box = surface_test::boxSkin(1, 2, 3);
    const ShellTopology c = surface_test::cylinder(1.0, 2.0);
    const std::vector<SurfaceItem> items{item(1, box, 0.3), item(2, c, 0.25, RegionElement::Quad)};
    {
        // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
        std::stop_source source;
        source.request_stop();
        MeshProgress progress;
        progress.stop = source.get_token();
        const auto out = meshSurfaces(items, {}, {.tolerance = kTol}, progress);
        REQUIRE(!out.has_value());
        CHECK(out.error().cancelled);
    }
    const SurfaceMesh one = meshed(items, {}, 1);
    const SurfaceMesh many = meshed(items, {}, 4);
    CHECK(one.types == many.types);
    CHECK(one.connectivity == many.connectivity);
    REQUIRE(one.nodes.size() == many.nodes.size());
    for (std::size_t k = 0; k < one.nodes.size(); ++k) {
        CHECK(one.nodes[k] == many.nodes[k]);
    }
}

TEST_CASE("REQ-027-21: the progress reaches the end with the stage", "[mesher][surface]")
{
    const ShellTopology box = surface_test::boxSkin(1, 1, 1);
    const std::vector<SurfaceItem> items{item(1, box, 0.3)};
    std::vector<double> reports;
    int lastDone = 0;
    int total = 0;
    MeshProgress progress;
    progress.report = [&](double f) { reports.push_back(f); };
    progress.stage = [&](fem::mesher::MeshStage stage, int done, int all) {
        CHECK(stage == fem::mesher::MeshStage::Surfaces);
        lastDone = std::max(lastDone, done);
        total = all;
    };
    const auto out = meshSurfaces(items, {}, {.tolerance = kTol, .threads = 1}, progress);
    REQUIRE(out.has_value());
    REQUIRE(!reports.empty());
    CHECK(reports.back() == 1.0);
    CHECK(total == 6);
    CHECK(lastDone == 6);
}

// NOLINTEND(bugprone-unchecked-optional-access)
