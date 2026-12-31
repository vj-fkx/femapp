// Feature 026: the plan of the sweeps (REQ-026-03, 08, 13 to 15).

#include "detail/sweep_plan.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/mesher/sweep_mesher.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <stop_token>
#include <utility>
#include <variant>
#include <vector>

namespace {

using Catch::Matchers::WithinAbs;
using fem::geom::ArcEntity;
using fem::geom::EntityId;
using fem::geom::LayerOptions;
using fem::geom::LineEntity;
using fem::geom::RegionElement;
using fem::geom::RegionLoop;
using fem::geom::RegionMethod;
using fem::geom::SweepKind;
using fem::geom::SweepShape;
using fem::geom::SweepWall;
using fem::geom::Vec3;
using fem::mesher::SweepConflict;
using fem::mesher::SweepItem;
using fem::mesher::detail::FaceId;
using fem::mesher::detail::PlannedItem;
using fem::mesher::detail::planSweeps;
using fem::mesher::detail::SweepPlan;
using fem::mesher::detail::SweepVolume;

constexpr double kPi = std::numbers::pi;
constexpr FaceId kStart{.kind = FaceId::Kind::Start};
constexpr FaceId kEnd{.kind = FaceId::Kind::End};

FaceId wall(int edge, int loop = 0)
{
    return {.kind = FaceId::Kind::Wall, .loop = loop, .edge = edge};
}

RegionLoop polygon(const std::vector<Vec3>& points)
{
    RegionLoop loop;
    for (std::size_t k = 0; k < points.size(); ++k) {
        loop.push_back(
            {.shape = LineEntity{.start = points[k], .end = points[(k + 1) % points.size()]}});
    }
    return loop;
}

// A whole circle about +z that starts at the angle `seam`; a hole is walked
// the other way.
RegionLoop circle(const Vec3& center, double radius, double seam, bool hole = false)
{
    return {{.shape = ArcEntity{.center = center,
                                .radius = radius,
                                .normal = Vec3::UnitZ(),
                                .startAngle = seam,
                                .endAngle = seam + (2 * kPi)},
             .reversed = hole}};
}

SweepShape extrusion(std::vector<RegionLoop> loops, const Vec3& vector,
                     const Vec3& normal = Vec3::UnitZ())
{
    SweepShape s;
    s.kind = SweepKind::Extrusion;
    s.section.normal = normal;
    s.section.loops = std::move(loops);
    s.vector = vector;
    return s;
}

// About +z, from the half plane y = 0, x > 0, whose section goes round from z
// to x.
SweepShape revolution(std::vector<RegionLoop> loops, double angle)
{
    SweepShape s;
    s.kind = SweepKind::Revolution;
    s.section.normal = Vec3::UnitY();
    s.section.loops = std::move(loops);
    s.angle = angle;
    return s;
}

// Edges: the inner wall (up), the top (out), the outer wall (down), the
// bottom (in).
RegionLoop ringSection(double r0, double r1, double z0, double z1)
{
    return polygon({Vec3(r0, 0, z0), Vec3(r0, 0, z1), Vec3(r1, 0, z1), Vec3(r1, 0, z0)});
}

// A box swept along the axis `axis`; the section starts at the corner and goes
// along the next axis first: edges +next, +last, -next, -last.
SweepShape block(const Vec3& corner, const Vec3& size, int axis = 2)
{
    const Vec3 u = size[(axis + 1) % 3] * Vec3::Unit((axis + 1) % 3);
    const Vec3 v = size[(axis + 2) % 3] * Vec3::Unit((axis + 2) % 3);
    return extrusion({polygon({corner, corner + u, corner + u + v, corner + v})},
                     size[axis] * Vec3::Unit(axis), Vec3::Unit(axis));
}

SweepItem item(int id, std::vector<SweepShape> modes, double size,
               std::optional<int> layers = std::nullopt)
{
    SweepItem out;
    out.id = EntityId{static_cast<std::uint64_t>(id)};
    out.modes = std::move(modes);
    out.size = size;
    out.layers.count = layers;
    return out;
}

SweepItem structured(SweepItem in, std::optional<std::array<int, 2>> divisions = std::nullopt)
{
    for (SweepShape& mode : in.modes) {
        mode.section.mesh.method = RegionMethod::Structured;
        mode.section.mesh.divisions = divisions;
    }
    return in;
}

SweepItem prisms(SweepItem in)
{
    for (SweepShape& mode : in.modes) {
        mode.section.mesh.element = RegionElement::Tri;
    }
    return in;
}

// The divisions of an edge, of an item, and of the layers.
int edgeCount(const PlannedItem& p, std::size_t edge, std::size_t loop = 0)
{
    return static_cast<int>(p.edges.at(loop).at(edge).size()) - 1;
}
int layerCount(const PlannedItem& p)
{
    return static_cast<int>(p.levels.size()) - 1;
}
bool hasNode(const std::vector<double>& nodes, double u)
{
    return std::ranges::any_of(nodes, [u](double x) { return std::abs(x - u) < 1e-9; });
}

// The nodes that the plan gives a face: the whole grid of a wall, or only
// the border.
std::vector<Vec3> faceNodes(const SweepPlan& plan, std::size_t i, const FaceId& face, bool border)
{
    const SweepVolume& volume = plan.volumes.at(i);
    const SweepShape& shape = volume.shape();
    const PlannedItem& p = plan.items.at(i);
    std::vector<Vec3> out;
    if (face.kind != FaceId::Kind::Wall) {
        const double level = face.kind == FaceId::Kind::End ? 1.0 : 0.0;
        for (std::size_t l = 0; l < p.edges.size(); ++l) {
            for (std::size_t e = 0; e < p.edges[l].size(); ++e) {
                for (const double s : p.edges[l][e]) {
                    const Vec3 q = volume.edgePoint(static_cast<int>(l), static_cast<int>(e), s);
                    out.push_back(sweepPoint(shape, q, level));
                }
            }
        }
        return out;
    }
    const std::vector<double>& nodes =
        p.edges.at(static_cast<std::size_t>(face.loop)).at(static_cast<std::size_t>(face.edge));
    for (std::size_t a = 0; a < nodes.size(); ++a) {
        for (std::size_t b = 0; b < p.levels.size(); ++b) {
            const bool side = a == 0 || a + 1 == nodes.size();
            const bool rim = !shape.fullTurn() && (b == 0 || b + 1 == p.levels.size());
            if (!border || side || rim) {
                out.push_back(sweepPoint(shape, volume.edgePoint(face.loop, face.edge, nodes[a]),
                                         p.levels[b]));
            }
        }
    }
    return out;
}

bool covers(const std::vector<Vec3>& a, const std::vector<Vec3>& b)
{
    return std::ranges::all_of(b, [&](const Vec3& p) {
        return std::ranges::any_of(a, [&](const Vec3& q) { return (p - q).norm() < 1e-8; });
    });
}

// What every plan has to hold: the nodes of the common faces the same from
// the two sides, growing fractions from 0 to 1, and the sources of the
// sections in order and in contact.
void checkPlan(const SweepPlan& plan)
{
    for (const auto& c : plan.contacts) {
        const bool walls =
            c.firstFace.kind == FaceId::Kind::Wall && c.secondFace.kind == FaceId::Kind::Wall;
        const std::vector<Vec3> a = faceNodes(plan, c.first, c.firstFace, !walls);
        const std::vector<Vec3> b = faceNodes(plan, c.second, c.secondFace, !walls);
        INFO("items " << c.first << " and " << c.second);
        CHECK(covers(a, b));
        CHECK(covers(b, a));
    }
    const auto grows = [](const std::vector<double>& f) {
        return f.size() >= 2 && f.front() == 0.0 && f.back() == 1.0 &&
               std::ranges::adjacent_find(f, [](double x, double y) { return y <= x; }) == f.end();
    };
    std::vector<std::size_t> at(plan.items.size(), plan.items.size());
    REQUIRE(plan.order.size() == plan.items.size());
    for (std::size_t k = 0; k < plan.order.size(); ++k) {
        at.at(plan.order[k]) = k;
    }
    for (std::size_t i = 0; i < plan.items.size(); ++i) {
        const PlannedItem& p = plan.items[i];
        CHECK(at[i] < plan.items.size());
        CHECK(grows(p.levels));
        for (const auto& loop : p.edges) {
            CHECK(std::ranges::all_of(loop, grows));
        }
        if (p.section == PlannedItem::Section::Own) {
            continue;
        }
        const FaceId own = p.ownEnd ? kEnd : kStart;
        CHECK(sameFace(plan.volumes[i], own, plan.volumes[p.source], p.sourceFace));
        if (p.section == PlannedItem::Section::Cap) {
            CHECK(at[p.source] < at[i]);
            CHECK(p.sourceFace.kind != FaceId::Kind::Wall);
            CHECK(p.sectionClass == plan.items[p.source].sectionClass);
        } else {
            CHECK(p.sourceFace.kind == FaceId::Kind::Wall);
        }
    }
}

SweepPlan planned(const std::vector<SweepItem>& items)
{
    auto plan = planSweeps(items, {.tolerance = 1e-9, .threads = 1});
    REQUIRE(plan.has_value());
    checkPlan(*plan);
    return std::move(*plan);
}

std::vector<SweepConflict> refused(const std::vector<SweepItem>& items)
{
    const auto plan = planSweeps(items, {.tolerance = 1e-9, .threads = 1});
    REQUIRE_FALSE(plan.has_value());
    CHECK_FALSE(plan.error().cancelled);
    return plan.error().conflicts;
}

void checkConflict(const std::vector<SweepConflict>& conflicts, SweepConflict::Kind kind, int first,
                   int second)
{
    REQUIRE(conflicts.size() == 1);
    CHECK(conflicts[0].kind == kind);
    CHECK(conflicts[0].first == EntityId{static_cast<std::uint64_t>(first)});
    CHECK(conflicts[0].second == EntityId{static_cast<std::uint64_t>(second)});
}

} // namespace

TEST_CASE("REQ-026-08: the divisions of a box alone, by its size", "[mesher][sweep_plan]")
{
    const SweepShape box = block(Vec3(1, 2, 3), Vec3(1, 2, 3));
    // Free and Quad: 1 / 0.3 and 2 / 0.3 rounded up, then to even numbers.
    SweepPlan plan = planned({item(1, {box}, 0.3)});
    CHECK(edgeCount(plan.items[0], 0) == 4);
    CHECK(edgeCount(plan.items[0], 1) == 8);
    CHECK(edgeCount(plan.items[0], 2) == 4);
    CHECK(edgeCount(plan.items[0], 3) == 8);
    CHECK(layerCount(plan.items[0]) == 10);
    for (std::size_t k = 0; k <= 10; ++k) {
        CHECK_THAT(plan.items[0].levels[k], WithinAbs(static_cast<double>(k) / 10, 1e-15));
    }
    CHECK(plan.items[0].section == PlannedItem::Section::Own);
    CHECK(plan.items[0].element == RegionElement::Quad);
    CHECK_FALSE(plan.items[0].propagated);
    CHECK(plan.contacts.empty());
    // Structured or in prisms, there is no parity.
    plan = planned({structured(item(1, {box}, 0.3))});
    CHECK(edgeCount(plan.items[0], 1) == 7);
    plan = planned({prisms(item(1, {box}, 0.3))});
    CHECK(edgeCount(plan.items[0], 1) == 7);
    CHECK(plan.items[0].element == RegionElement::Tri);
    // The number of the user, and the divisions of a structured region.
    plan = planned({structured(item(1, {box}, 0.3, 5), std::array{3, 11})});
    CHECK(layerCount(plan.items[0]) == 5);
    CHECK(edgeCount(plan.items[0], 0) == 3);
    CHECK(edgeCount(plan.items[0], 1) == 11);
    CHECK(edgeCount(plan.items[0], 2) == 3);
    CHECK(edgeCount(plan.items[0], 3) == 11);
    CHECK_FALSE(plan.items[0].propagated);
}

TEST_CASE("REQ-026-08: graded layers are in geometric progression", "[mesher][sweep_plan]")
{
    SweepItem one = item(1, {block(Vec3::Zero(), Vec3(1, 1, 2))}, 0.5, 5);
    one.layers.ratio = 16.0;
    const auto layers = [&](LayerOptions::Grading grading) {
        one.layers.grading = grading;
        const SweepPlan plan = planned({one});
        const std::vector<double>& f = plan.items[0].levels;
        std::vector<double> h;
        for (std::size_t k = 0; k + 1 < f.size(); ++k) {
            h.push_back(f[k + 1] - f[k]);
        }
        REQUIRE(h.size() == 5);
        return h;
    };
    // 1, 2, 4, 8, 16 of 31.
    std::vector<double> h = layers(LayerOptions::Grading::Start);
    for (std::size_t k = 0; k < 5; ++k) {
        CHECK_THAT(h[k], WithinAbs(std::pow(2.0, static_cast<double>(k)) / 31, 1e-14));
    }
    h = layers(LayerOptions::Grading::End);
    for (std::size_t k = 0; k < 5; ++k) {
        CHECK_THAT(h[4 - k], WithinAbs(std::pow(2.0, static_cast<double>(k)) / 31, 1e-14));
    }
    // 1, 4, 16, 4, 1 of 26.
    h = layers(LayerOptions::Grading::Both);
    const std::array<double, 5> both{1, 4, 16, 4, 1};
    for (std::size_t k = 0; k < 5; ++k) {
        CHECK_THAT(h[k], WithinAbs(both.at(k) / 26, 1e-14));
    }
}

TEST_CASE("REQ-026-08: the layers of a revolution, at most 30 degrees each", "[mesher][sweep_plan]")
{
    const std::vector<RegionLoop> ring{ringSection(1, 2, 0, 1)};
    const auto layers = [&](double angle, double size, std::optional<int> count = std::nullopt) {
        return layerCount(planned({item(1, {revolution(ring, angle)}, size, count)}).items[0]);
    };
    CHECK(layers(kPi / 2, 10.0) == 3);
    CHECK(layers(kPi / 2 + 0.01, 10.0) == 4);
    CHECK(layers(kPi / 2, 0.5) == 7); // the arc of radius 2 is pi: 6.28 halves
    CHECK(layers(2 * kPi, 10.0) == 12);
    CHECK(layers(kPi / 2, 10.0, 2) == 2); // the number of the user wins
    CHECK(layers(2 * kPi, 10.0, 2) == 3); // but a turn needs three
    // A full turn has no grading.
    SweepItem turn = item(1, {revolution(ring, 2 * kPi)}, 10.0, 8);
    turn.layers.grading = LayerOptions::Grading::Start;
    turn.layers.ratio = 3.0;
    CHECK_THAT(planned({turn}).items[0].levels[1], WithinAbs(1.0 / 8, 1e-15));
    // Graded, the largest layer still keeps the 30 degrees.
    SweepItem quarter = item(1, {revolution(ring, kPi / 2)}, 10.0);
    quarter.layers.grading = LayerOptions::Grading::End;
    quarter.layers.ratio = 4.0;
    const SweepPlan plan = planned({quarter});
    const std::vector<double>& f = plan.items[0].levels;
    CHECK(f[1] - f[0] <= 1.0 / 3 + 1e-9);
    CHECK_THAT((f[1] - f[0]) / (f[f.size() - 1] - f[f.size() - 2]), WithinAbs(4.0, 1e-9));
}

TEST_CASE("REQ-026-06: a circle gets the elements of its curvature", "[mesher][sweep_plan]")
{
    // R pi / 8: 16 round the circle, whatever the size.
    const SweepShape rod = extrusion({circle(Vec3::Zero(), 1.0, 0.3)}, Vec3(0, 0, 1));
    CHECK(edgeCount(planned({item(1, {rod}, 5.0)}).items[0], 0) == 16);
    CHECK(edgeCount(planned({item(1, {rod}, 0.1)}).items[0], 0) >= 63); // 62.8
}

TEST_CASE("REQ-026-13, 14: two boxes side by side, the finer one tells", "[mesher][sweep_plan]")
{
    const SweepPlan plan = planned({item(1, {block(Vec3::Zero(), Vec3::Ones())}, 0.5),
                                    item(2, {block(Vec3(1, 0, 0), Vec3::Ones())}, 0.25)});
    REQUIRE(plan.contacts.size() == 1);
    CHECK(plan.contacts[0].firstFace == wall(1));
    CHECK(plan.contacts[0].secondFace == wall(3));
    CHECK(edgeCount(plan.items[0], 1) == 4);
    CHECK(layerCount(plan.items[0]) == 4);
    CHECK(edgeCount(plan.items[0], 0) == 2); // its own
    CHECK(edgeCount(plan.items[0], 3) == 2);
    CHECK(plan.items[0].propagated);
    CHECK_FALSE(plan.items[1].propagated);
    CHECK(plan.items[0].sectionClass != plan.items[1].sectionClass);
}

TEST_CASE("REQ-026-13, 14: a box on another has its section", "[mesher][sweep_plan]")
{
    const SweepShape low = block(Vec3::Zero(), Vec3::Ones());
    const SweepShape high = block(Vec3(0, 0, 1), Vec3::Ones());
    SweepPlan plan = planned({item(1, {low}, 0.5), item(2, {high}, 0.5)});
    CHECK(plan.items[0].section == PlannedItem::Section::Own);
    CHECK(plan.items[1].section == PlannedItem::Section::Cap);
    CHECK(plan.items[1].source == 0);
    CHECK(plan.items[1].sourceFace == kEnd);
    CHECK_FALSE(plan.items[1].ownEnd);
    CHECK_FALSE(plan.items[0].propagated);
    CHECK_FALSE(plan.items[1].propagated);
    // Prisms of one are for both; the structured one is the source.
    plan =
        planned({item(1, {low}, 0.5), prisms(structured(item(2, {high}, 0.5), std::array{3, 5}))});
    CHECK(plan.items[1].section == PlannedItem::Section::Own);
    CHECK(plan.items[0].section == PlannedItem::Section::Cap);
    CHECK(plan.items[0].ownEnd);
    CHECK(plan.items[0].sourceFace == kStart);
    CHECK(plan.order == std::vector<std::size_t>{1, 0});
    CHECK(plan.items[0].element == RegionElement::Tri);
    CHECK(plan.items[0].propagated);
    CHECK_FALSE(plan.items[1].propagated);
    CHECK(edgeCount(plan.items[0], 0) == 3);
    CHECK(edgeCount(plan.items[0], 1) == 5);
}

TEST_CASE("REQ-026-14: crossed walls, the edges of one along the sweep of the other",
          "[mesher][sweep_plan]")
{
    // The second is swept along y; its section starts along z.
    const SweepPlan plan = planned({item(1, {block(Vec3::Zero(), Vec3::Ones())}, 0.5),
                                    item(2, {block(Vec3(1, 0, 0), Vec3::Ones(), 1)}, 0.25, 6)});
    REQUIRE(plan.contacts.size() == 1);
    CHECK(plan.contacts[0].firstFace == wall(1));
    CHECK(plan.contacts[0].secondFace == wall(0));
    CHECK(edgeCount(plan.items[0], 1) == 6);
    CHECK(layerCount(plan.items[0]) == 4);
}

TEST_CASE("REQ-026-08, 14: the grading goes to the neighbours, turned as they are",
          "[mesher][sweep_plan]")
{
    SweepItem first = item(1, {block(Vec3::Zero(), Vec3::Ones())}, 0.5, 4);
    first.layers.grading = LayerOptions::Grading::Start;
    first.layers.ratio = 8.0;
    // Swept downwards: thin at its end.
    SweepShape down = block(Vec3(1, 0, 1), Vec3::Ones());
    down.section.normal = -Vec3::UnitZ();
    down.section.loops = {polygon({Vec3(1, 0, 1), Vec3(1, 1, 1), Vec3(2, 1, 1), Vec3(2, 0, 1)})};
    down.vector = -Vec3::UnitZ();
    SweepItem second = item(2, {down}, 0.5);
    second.layers.grading = LayerOptions::Grading::Start; // another one: it loses
    second.layers.ratio = 2.0;
    // And swept along y: the levels are on an edge, 0 -> 1 along z.
    const SweepItem third = item(3, {block(Vec3(-1, 0, 0), Vec3::Ones(), 1)}, 0.5);
    const SweepPlan plan = planned({first, second, third});
    CHECK(plan.contacts.size() == 2);
    // 1, 2, 4, 8 of 15.
    CHECK_THAT(plan.items[0].levels[1], WithinAbs(1.0 / 15, 1e-14));
    CHECK_THAT(plan.items[1].levels[1], WithinAbs(8.0 / 15, 1e-14));
    CHECK_THAT(plan.items[2].edges[0][2][1], WithinAbs(8.0 / 15, 1e-14)); // -z at x = 0
    CHECK_THAT(plan.items[2].edges[0][0][1], WithinAbs(0.5, 1e-14));
    CHECK_FALSE(plan.items[0].propagated);
    CHECK(plan.items[1].propagated);
    CHECK(plan.items[2].propagated);
}

TEST_CASE("REQ-026-14, 15: the numbers of the user beat the sizes, two different ones are a "
          "conflict",
          "[mesher][sweep_plan]")
{
    const SweepShape a = block(Vec3::Zero(), Vec3::Ones());
    const SweepShape b = block(Vec3(1, 0, 0), Vec3::Ones());
    const SweepShape c = block(Vec3(2, 0, 0), Vec3::Ones());
    SweepPlan plan = planned({item(1, {a}, 0.5), item(2, {b}, 0.1), item(3, {c}, 0.5, 3)});
    CHECK(layerCount(plan.items[0]) == 3);
    CHECK(layerCount(plan.items[1]) == 3);
    CHECK(plan.items[1].propagated);
    CHECK(edgeCount(plan.items[2], 3) == 10); // along y nobody gave a number
    CHECK(plan.items[2].propagated);
    plan = planned({item(1, {a}, 0.5), item(2, {b}, 0.5), item(3, {c}, 0.5, 3)});
    CHECK(plan.items[1].propagated);
    CHECK_FALSE(plan.items[2].propagated);

    auto conflicts = refused({item(1, {a}, 0.5, 4), item(2, {b}, 0.1), item(3, {c}, 0.5, 3)});
    checkConflict(conflicts, SweepConflict::Kind::Divisions, 1, 3);
    conflicts = refused({item(1, {a}, 0.5, 4), item(2, {b}, 0.5, 7)});
    checkConflict(conflicts, SweepConflict::Kind::Divisions, 1, 2);
    CHECK_THAT(conflicts[0].at.x(), WithinAbs(1.0, 1e-9)); // on the common face
    CHECK_THAT(conflicts[0].at.z(), WithinAbs(0.5, 1e-9));

    // The divisions of the regions, along y.
    plan = planned({structured(item(1, {a}, 0.5), std::array{3, 4}),
                    structured(item(2, {b}, 0.5), std::array{6, 4})});
    CHECK(edgeCount(plan.items[0], 0) == 3);
    CHECK(edgeCount(plan.items[1], 0) == 6);
    checkConflict(refused({structured(item(1, {a}, 0.5), std::array{3, 4}),
                           structured(item(2, {b}, 0.5), std::array{3, 5})}),
                  SweepConflict::Kind::Divisions, 1, 2);
    // Against the layers of one swept along y.
    checkConflict(refused({structured(item(1, {a}, 0.5), std::array{3, 4}),
                           item(2, {block(Vec3(1, 0, 0), Vec3::Ones(), 1)}, 0.5, 9)}),
                  SweepConflict::Kind::Divisions, 1, 2);
}

TEST_CASE("REQ-026-14: a free Quad section makes its border even", "[mesher][sweep_plan]")
{
    // Five layers along the edge of a free Quad section: six, said so.
    const SweepShape a = block(Vec3::Zero(), Vec3::Ones());
    const SweepShape b = block(Vec3(1, 0, 0), Vec3::Ones(), 1);
    SweepPlan plan = planned({item(1, {a}, 0.5), item(2, {b}, 0.5, 5)});
    CHECK(edgeCount(plan.items[0], 1) == 6);
    CHECK(layerCount(plan.items[1]) == 6);
    CHECK(plan.items[1].propagated);
    // In prisms or structured, five.
    plan = planned({prisms(item(1, {a}, 0.5)), item(2, {b}, 0.5, 5)});
    CHECK(layerCount(plan.items[1]) == 5);
    CHECK_FALSE(plan.items[1].propagated);
    plan = planned({structured(item(1, {a}, 0.5)), item(2, {b}, 0.5, 5)});
    CHECK(edgeCount(plan.items[0], 1) == 5);
    CHECK(edgeCount(plan.items[0], 3) == 5); // the opposite side of the grid
    CHECK(plan.items[0].propagated);
}

TEST_CASE("REQ-026-06, 14: opposite sides of a grid have the same total", "[mesher][sweep_plan]")
{
    // A trapezoid: the longer side tells.
    const SweepShape trapezoid = extrusion(
        {polygon({Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(3, 1, 0), Vec3(1, 1, 0)})}, Vec3(0, 0, 1));
    SweepPlan plan = planned({structured(item(1, {trapezoid}, 0.5))});
    CHECK(edgeCount(plan.items[0], 0) == 8);
    CHECK(edgeCount(plan.items[0], 2) == 8);
    CHECK(edgeCount(plan.items[0], 1) == 3); // sqrt 2 / 0.5
    // A triangle: the sides at the apex are opposite (021), the base is free.
    const SweepShape triangle =
        extrusion({polygon({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 3, 0)})}, Vec3(0, 0, 1));
    plan = planned({structured(item(1, {triangle}, 0.5))});
    CHECK(edgeCount(plan.items[0], 1) == 7); // sqrt 10 / 0.5
    CHECK(edgeCount(plan.items[0], 2) == 7);
    CHECK(edgeCount(plan.items[0], 0) == 2);
    // A side of two edges against one: 2 + 1 divisions, and 3.
    const SweepShape split = extrusion(
        {polygon({Vec3(0, 0, 0), Vec3(0.7, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0)})},
        Vec3(0, 0, 1));
    plan = planned({structured(item(1, {split}, 0.5))});
    CHECK(edgeCount(plan.items[0], 0) == 2);
    CHECK(edgeCount(plan.items[0], 1) == 1);
    CHECK(edgeCount(plan.items[0], 3) == 3);
    // With a number for that side: shared by length.
    plan = planned({structured(item(1, {split}, 0.5), std::array{10, 2})});
    CHECK(edgeCount(plan.items[0], 0) == 7);
    CHECK(edgeCount(plan.items[0], 1) == 3);
    CHECK(edgeCount(plan.items[0], 3) == 10);
    // A neighbour gives the number of the edge 0: the other edge of the side
    // keeps its own, and the opposite one has the sum.
    const SweepShape below = block(Vec3(0, -1, 0), Vec3(0.7, 1, 1), 0); // edges along y, z
    plan = planned({structured(item(1, {split}, 0.5)), item(2, {below}, 0.5, 6)});
    CHECK(edgeCount(plan.items[0], 0) == 6);
    CHECK(edgeCount(plan.items[0], 0) + edgeCount(plan.items[0], 1) == edgeCount(plan.items[0], 3));
    // Holes: no corners, so it is free.
    const SweepShape holed = extrusion({block(Vec3::Zero(), Vec3::Ones()).section.loops[0],
                                        circle(Vec3(0.5, 0.5, 0), 0.2, 0.0, true)},
                                       Vec3(0, 0, 1));
    plan = planned({structured(item(1, {holed}, 0.2))});
    CHECK(edgeCount(plan.items[0], 0) % 2 == 0);
    CHECK(edgeCount(plan.items[0], 0, 1) >= 8);
}

TEST_CASE("REQ-026-14: a picked corner inside an edge has a node", "[mesher][sweep_plan]")
{
    // The unit circle as a grid: corners at 0, 90, 200 and 270 degrees.
    SweepShape rod = extrusion({circle(Vec3::Zero(), 1.0, 0.0)}, Vec3(0, 0, 1));
    for (const double degrees : {0.0, 90.0, 200.0, 270.0}) {
        const double a = degrees * kPi / 180;
        rod.section.mesh.corners.emplace_back(std::cos(a), std::sin(a), 0);
    }
    const SweepPlan plan = planned({structured(item(1, {rod}, 1.0), std::array{3, 5})});
    const std::vector<double>& f = plan.items[0].edges[0][0];
    REQUIRE(f.size() == 17); // 3 + 5 + 3 + 5
    CHECK_THAT(f[3], WithinAbs(0.25, 1e-9));
    CHECK_THAT(f[8], WithinAbs(200.0 / 360, 1e-9));
    CHECK_THAT(f[11], WithinAbs(0.75, 1e-9));
}

TEST_CASE("REQ-026-13: stacked cylinders whose seams differ", "[mesher][sweep_plan]")
{
    const SweepShape low = extrusion({circle(Vec3::Zero(), 1.0, 0.0)}, Vec3(0, 0, 1));
    const SweepShape high = extrusion({circle(Vec3(0, 0, 1), 1.0, 1.0)}, Vec3(0, 0, 2));
    const SweepShape top = extrusion({circle(Vec3(0, 0, 3), 1.0, 2.5)}, Vec3(0, 0, 1));
    const SweepPlan plan =
        planned({item(1, {low}, 0.4), item(2, {high}, 0.4), item(3, {top}, 0.4)});
    CHECK(plan.contacts.size() == 2);
    // The cuts go through the one in the middle, both ways.
    CHECK(hasNode(plan.items[0].edges[0][0], 1.0 / (2 * kPi)));
    CHECK(hasNode(plan.items[0].edges[0][0], 2.5 / (2 * kPi)));
    CHECK(hasNode(plan.items[2].edges[0][0], 1.0 - (2.5 / (2 * kPi))));
    CHECK(edgeCount(plan.items[0], 0) >= 16);
    CHECK(edgeCount(plan.items[0], 0) == edgeCount(plan.items[2], 0));
    // As many as it takes to be even in each of the three pieces.
    CHECK(edgeCount(plan.items[0], 0) % 2 == 0);
    CHECK(plan.items[0].sectionClass == plan.items[2].sectionClass);
}

TEST_CASE("REQ-026-13: a cylinder in a tube, extruded or turned", "[mesher][sweep_plan]")
{
    const SweepShape rod = extrusion({circle(Vec3::Zero(), 1.0, 0.7)}, Vec3(0, 0, 2));
    const SweepShape turnedRod = revolution({ringSection(0, 1, 0, 2)}, 2 * kPi);
    const SweepShape tube = extrusion(
        {circle(Vec3::Zero(), 2.0, 0.2), circle(Vec3::Zero(), 1.0, 2.0, true)}, Vec3(0, 0, 2));
    const SweepShape turnedTube = revolution({ringSection(1, 2, 0, 2)}, 2 * kPi);
    // Extruded both: the seams at 0.7 and at 2.
    SweepPlan plan = planned({item(1, {rod}, 0.5), item(2, {tube}, 0.5)});
    REQUIRE(plan.contacts.size() == 1);
    CHECK(plan.contacts[0].secondFace == wall(0, 1));
    CHECK(hasNode(plan.items[0].edges[0][0], 1.3 / (2 * kPi)));
    CHECK(hasNode(plan.items[1].edges[1][0], 1.3 / (2 * kPi))); // walked back
    CHECK(edgeCount(plan.items[0], 0) == edgeCount(plan.items[1], 0, 1));
    // The tube turned: the levels go round, with one at the seam.
    plan = planned({item(1, {rod}, 0.5), item(2, {turnedTube}, 0.5, 40)});
    REQUIRE(plan.contacts.size() == 1);
    CHECK(hasNode(plan.items[1].levels, 0.7 / (2 * kPi)));
    CHECK(edgeCount(plan.items[0], 0) == 40);
    CHECK(layerCount(plan.items[0]) == edgeCount(plan.items[1], 0));
    // The rod turned; and both.
    plan = planned({item(1, {turnedRod}, 0.5), item(2, {tube}, 0.5)});
    CHECK(plan.contacts.size() == 1);
    CHECK(hasNode(plan.items[0].levels, 2.0 / (2 * kPi)));
    plan = planned({item(1, {turnedRod}, 0.5), item(2, {turnedTube}, 0.5)});
    CHECK(plan.contacts.size() == 1);
    CHECK(layerCount(plan.items[0]) == 26); // 4 pi / 0.5, of the tube
    CHECK_FALSE(plan.items[1].propagated);
}

TEST_CASE("REQ-026-13: turned to an angle, two full turns with other sections",
          "[mesher][sweep_plan]")
{
    // The tube starts at 1 radian and goes round the other way.
    const Eigen::AngleAxisd turn(1.0, Vec3::UnitZ());
    SweepShape tube = revolution({ringSection(1, 2, 0, 1)}, 2 * kPi);
    tube.section.normal = turn * -Vec3::UnitY();
    tube.axisDirection = -Vec3::UnitZ();
    tube.section.loops = {polygon(
        {turn * Vec3(1, 0, 0), turn * Vec3(2, 0, 0), turn * Vec3(2, 0, 1), turn * Vec3(1, 0, 1)})};
    const SweepShape rod = revolution({ringSection(0, 1, 0, 1)}, 2 * kPi);
    const SweepPlan plan = planned({item(1, {rod}, 0.4), item(2, {tube}, 0.4)});
    REQUIRE(plan.contacts.size() == 1);
    CHECK(hasNode(plan.items[0].levels, 1.0 / (2 * kPi)));
    CHECK(hasNode(plan.items[1].levels, 1.0 / (2 * kPi)));
}

TEST_CASE("REQ-026-14: a cap on a wall takes its grid", "[mesher][sweep_plan]")
{
    const SweepItem a = item(1, {block(Vec3::Zero(), Vec3::Ones())}, 0.5);
    const SweepItem b = item(2, {block(Vec3(1, 0, 0), Vec3::Ones(), 0)}, 0.25);
    const SweepItem c = item(3, {block(Vec3(2, 0, 0), Vec3::Ones(), 0)}, 0.5);
    const SweepPlan plan = planned({c, a, prisms(b)});
    CHECK(plan.items[2].section == PlannedItem::Section::Wall);
    CHECK(plan.items[2].source == 1);
    CHECK(plan.items[2].sourceFace == wall(1));
    CHECK_FALSE(plan.items[2].ownEnd);
    // The next one takes it from there: quadrilaterals for all.
    CHECK(plan.items[0].section == PlannedItem::Section::Cap);
    CHECK(plan.items[0].source == 2);
    CHECK(plan.items[0].sourceFace == kEnd);
    CHECK(plan.items[0].element == RegionElement::Quad);
    CHECK(plan.items[2].element == RegionElement::Quad);
    CHECK(plan.items[2].propagated);
    CHECK(edgeCount(plan.items[1], 1) == 4);
    CHECK(layerCount(plan.items[1]) == 4);
}

TEST_CASE("REQ-026-13, 14: a half cylinder on the wall of a turned one", "[mesher][sweep_plan]")
{
    // The top of the turned one is a half disc: an edge of radius 1 swept by
    // 180 degrees. The one above has it as its section, with the diameter in
    // one edge: a node at its middle.
    const SweepShape turned = revolution({ringSection(0, 1, 0, 1)}, kPi);
    const SweepShape above =
        extrusion({{{.shape = ArcEntity{.center = Vec3(0, 0, 1),
                                        .radius = 1.0,
                                        .normal = Vec3::UnitZ(),
                                        .startAngle = 0.0,
                                        .endAngle = kPi}},
                    {.shape = LineEntity{.start = Vec3(-1, 0, 1), .end = Vec3(1, 0, 1)}}}},
                  Vec3(0, 0, 1));
    const SweepPlan plan = planned({item(1, {turned}, 0.3), item(2, {above}, 0.3)});
    REQUIRE(plan.contacts.size() == 1);
    CHECK(plan.contacts[0].firstFace == wall(1));
    CHECK(plan.items[1].section == PlannedItem::Section::Wall);
    CHECK(hasNode(plan.items[1].edges[0][1], 0.5));
    CHECK(edgeCount(plan.items[1], 1) == 2 * edgeCount(plan.items[0], 1));
}

TEST_CASE("REQ-026-13, 14: eight boxes, whatever their modes", "[mesher][sweep_plan]")
{
    for (const bool allModes : {true, false}) {
        std::vector<SweepItem> items;
        for (int k = 0; k < 8; ++k) {
            const int level = k / 4;
            const Vec3 corner(k % 2, (k / 2) % 2, level);
            std::vector<SweepShape> modes;
            for (int axis = 0; axis < 3; ++axis) {
                if (allModes || axis == k % 3) {
                    modes.push_back(block(corner, Vec3::Ones(), axis));
                }
            }
            items.push_back(item(k + 1, std::move(modes), k == 5 ? 0.2 : 0.5));
        }
        const SweepPlan plan = planned(items);
        CHECK(plan.contacts.size() == 12);
        for (const PlannedItem& p : plan.items) {
            CHECK(p.mode == 0);
        }
    }
}

TEST_CASE("REQ-026-13: a ring of turned pieces closes on its section", "[mesher][sweep_plan]")
{
    std::vector<SweepItem> items;
    for (int k = 0; k < 4; ++k) {
        SweepShape quarter = revolution({}, kPi / 2);
        const Eigen::AngleAxisd turn(k * kPi / 2, Vec3::UnitZ());
        quarter.section.normal = turn * Vec3::UnitY();
        std::vector<Vec3> points;
        for (const auto& edge : ringSection(1, 2, 0, 1)) {
            points.push_back(turn * std::get<LineEntity>(edge.shape).start);
        }
        quarter.section.loops = {polygon(points)};
        items.push_back(item(k + 1, {quarter}, k == 2 ? 0.25 : 0.5));
    }
    const SweepPlan plan = planned(items);
    CHECK(plan.contacts.size() == 4);
    for (const PlannedItem& p : plan.items) {
        CHECK(p.sectionClass == 0);
        CHECK(edgeCount(p, 0) == 4);
    }
    CHECK(layerCount(plan.items[0]) == 7); // pi / 0.5
    CHECK(layerCount(plan.items[2]) == 13);
}

TEST_CASE("REQ-026-03: a solid takes the mode that joins it", "[mesher][sweep_plan]")
{
    // A square on its corner turned by 90 degrees about an axis through that
    // corner. A quadrilateral has a single node there, so no wall can give it
    // its grid.
    const std::vector<Vec3> diamond{Vec3(0, 0, 0), Vec3(1, 0, 1), Vec3(2, 0, 0), Vec3(1, 0, -1)};
    const SweepShape turned = revolution({polygon(diamond)}, kPi / 2);
    // The prism on the other side of its start: along its sides, or along y.
    const Vec3 back(0, -1, 0);
    const SweepShape along =
        extrusion({polygon({diamond[0], diamond[0] + back, diamond[3] + back, diamond[3]})},
                  Vec3(1, 0, 1), Vec3(1, 0, 1).normalized());
    const std::vector<Vec3> flipped{diamond[0], diamond[3], diamond[2], diamond[1]};
    const SweepShape across = extrusion({polygon(flipped)}, back, back);

    SweepPlan plan = planned({item(1, {turned}, 0.5), item(2, {along, across}, 0.5)});
    REQUIRE(plan.contacts.size() == 1);
    CHECK(plan.items[1].mode == 1);
    // Alone, the first of its modes.
    CHECK(planned({item(2, {along, across}, 0.5)}).items[0].mode == 0);
    // With the first only, there is no mesh.
    const auto conflicts = refused({item(1, {turned}, 0.5), item(2, {along}, 0.5)});
    checkConflict(conflicts, SweepConflict::Kind::Modes, 1, 2);
    CHECK_THAT(conflicts[0].at.y(), WithinAbs(0.0, 1e-9));
    // Neither through a third one between them.
    std::vector<Vec3> moved;
    moved.reserve(diamond.size());
    for (const Vec3& p : diamond) {
        moved.emplace_back(p + back);
    }
    const SweepShape between = extrusion({polygon(moved)}, -back, -back);
    SweepShape far = along;
    far.section.loops = {polygon(
        {diamond[0] + back, diamond[0] + (2 * back), diamond[3] + (2 * back), diamond[3] + back})};
    CHECK(refused({item(1, {turned}, 0.5), item(2, {between}, 0.5), item(3, {far}, 0.5)})[0].kind ==
          SweepConflict::Kind::Modes);
}

TEST_CASE("REQ-026-03, 15: a ball in a shell, about the same axis", "[mesher][sweep_plan]")
{
    const auto half = [](const Vec3& axis, double r0, double r1) {
        // From -axis to +axis by the side `out`; the section is in the plane
        // of both.
        const Vec3 out = axis.cross(Vec3::UnitY()).normalized();
        const Vec3 normal = out.cross(axis).normalized();
        const auto arc = [&](double r, bool reversed) {
            fem::geom::RegionEdge edge{.shape = ArcEntity{}, .reversed = reversed};
            // The angles from the axes of the plane, which are not known here:
            // an ellipse of ratio 1 has its own.
            edge.shape = fem::geom::EllipseEntity{.center = Vec3::Zero(),
                                                  .majorAxis = r * out,
                                                  .ratio = 1.0,
                                                  .normal = normal,
                                                  .startParameter = -kPi / 2,
                                                  .endParameter = kPi / 2};
            return edge;
        };
        const auto line = [](const Vec3& a, const Vec3& b) {
            return fem::geom::RegionEdge{.shape = LineEntity{.start = a, .end = b}};
        };
        SweepShape s;
        s.kind = SweepKind::Revolution;
        s.section.normal = normal;
        s.axisDirection = -axis; // its normal leaves the plane
        s.angle = 2 * kPi;
        if (r0 > 0.0) {
            s.section.loops = {{arc(r1, false), line(r1 * axis, r0 * axis), arc(r0, true),
                                line(-r0 * axis, -r1 * axis)}};
        } else {
            s.section.loops = {{arc(r1, false), line(r1 * axis, -r1 * axis)}};
        }
        return s;
    };
    const SweepShape shell = half(Vec3::UnitX(), 1.0, 2.0);
    const SweepShape upright = half(Vec3::UnitZ(), 0.0, 1.0);
    const SweepShape lying = half(Vec3::UnitX(), 0.0, 1.0);
    const SweepPlan plan = planned({item(1, {upright, lying}, 0.5), item(2, {shell}, 0.5)});
    REQUIRE(plan.contacts.size() == 1);
    CHECK(plan.items[0].mode == 1);
    checkConflict(refused({item(1, {upright}, 0.5), item(2, {shell}, 0.5)}),
                  SweepConflict::Kind::Modes, 1, 2);
}

TEST_CASE("REQ-026-13, 15: the faces of a wall divided along the sweep are cuts",
          "[mesher][sweep_plan]")
{
    SweepShape tall = block(Vec3::Zero(), Vec3(1, 1, 2));
    tall.walls = {{SweepWall{.parts = {{.face = 0, .from = 0.0, .to = 0.3},
                                       {.face = 1, .from = 0.3, .to = 1.0}}},
                   SweepWall{.parts = {{.face = 2}}}, SweepWall{.parts = {{.face = 3}}},
                   SweepWall{.parts = {{.face = 4}}}}};
    const SweepShape beside = block(Vec3(1, 0, 0), Vec3(1, 1, 2), 1); // z is its edge 0
    SweepPlan plan = planned({item(1, {tall}, 0.5), item(2, {beside}, 0.5)});
    CHECK(hasNode(plan.items[0].levels, 0.3));
    CHECK(hasNode(plan.items[1].edges[0][0], 0.3));
    CHECK_FALSE(hasNode(plan.items[1].edges[0][2], 0.7));
    // 0.6 and 1.4 by 0.5, each even: 2 and 4.
    CHECK(layerCount(plan.items[0]) == 6);
    // Ten layers, shared by length.
    plan = planned({item(1, {tall}, 0.5, 10)});
    CHECK_THAT(plan.items[0].levels[3], WithinAbs(0.3, 1e-12));
    CHECK(layerCount(plan.items[0]) == 10);
    // A single layer in the neighbour has no room for the cut.
    checkConflict(
        refused({item(1, {tall}, 0.5), item(2, {block(Vec3(1, 0, 0), Vec3(1, 1, 2))}, 0.5, 1)}),
        SweepConflict::Kind::Divisions, 1, 2);
}

TEST_CASE("REQ-026-12: the same plan with any threads; it stops when asked", "[mesher][sweep_plan]")
{
    std::vector<SweepItem> items;
    for (int k = 0; k < 27; ++k) {
        const int level = k / 9;
        const Vec3 corner(k % 3, (k / 3) % 3, level);
        items.push_back(item(k + 1,
                             {block(corner, Vec3::Ones(), 0), block(corner, Vec3::Ones(), 1),
                              block(corner, Vec3::Ones(), 2)},
                             0.2 + (0.01 * k)));
    }
    const auto one = planSweeps(items, {.tolerance = 1e-9, .threads = 1});
    const auto all = planSweeps(items, {.tolerance = 1e-9, .threads = 0});
    REQUIRE(one.has_value());
    REQUIRE(all.has_value());
    checkPlan(*one);
    CHECK(one->contacts.size() == 54);
    CHECK(one->order == all->order);
    REQUIRE(one->contacts.size() == all->contacts.size());
    for (std::size_t c = 0; c < one->contacts.size(); ++c) {
        CHECK(one->contacts[c].first == all->contacts[c].first);
        CHECK(one->contacts[c].firstFace == all->contacts[c].firstFace);
        CHECK(one->contacts[c].secondFace == all->contacts[c].secondFace);
    }
    for (std::size_t i = 0; i < items.size(); ++i) {
        CHECK(one->items[i].edges == all->items[i].edges);
        CHECK(one->items[i].levels == all->items[i].levels);
        CHECK(one->items[i].source == all->items[i].source);
    }
    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source stop;
    stop.request_stop();
    const auto stopped = planSweeps(items, {.tolerance = 1e-9, .threads = 1}, stop.get_token());
    REQUIRE_FALSE(stopped.has_value());
    CHECK(stopped.error().cancelled);
    CHECK(planned({}).items.empty());
}

// Hidden: the time of the plan of 1000 linked blocks (NFR-026-01).
TEST_CASE("NFR-026-01: the plan of 1000 linked blocks", "[.benchmark][sweep_plan]")
{
    for (const double gap : {0.0, 0.5}) {
        for (const int modes : {1, 3}) {
            std::vector<SweepItem> items;
            for (int k = 0; k < 1000; ++k) {
                const int level = k / 100;
                const Vec3 corner = (1.0 + gap) * Vec3(k % 10, (k / 10) % 10, level);
                std::vector<SweepShape> shapes;
                shapes.reserve(static_cast<std::size_t>(modes));
                for (int axis = 0; axis < modes; ++axis) {
                    shapes.push_back(block(corner, Vec3::Ones(), axis));
                }
                items.push_back(item(k + 1, std::move(shapes), 0.1));
            }
            const auto start = std::chrono::steady_clock::now();
            const auto plan = planSweeps(items, {.tolerance = 1e-9, .threads = 0});
            const std::chrono::duration<double> took = std::chrono::steady_clock::now() - start;
            REQUIRE(plan.has_value());
            CHECK(plan->contacts.size() == (gap > 0.0 ? 0 : 2700));
            WARN(modes << " modes, gap " << gap << ": " << took.count() << " s");
        }
    }
}
