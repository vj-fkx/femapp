// Feature 026: the swept meshes (REQ-026-06 to 14, NFR-026-02, 03).

#include "detail/node_merge.hpp"
#include "detail/quality_kernels.hpp"
#include "detail/sweep_build.hpp"
#include "detail/sweep_plan.hpp"
#include "detail/sweep_volume.hpp"

#include <fem/core/mesh_surface.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/mesher/sweep_mesher.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <numbers>
#include <random>
#include <set>
#include <span>
#include <stop_token>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace {

using Catch::Approx;
using fem::core::ElementType;
using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::RegionEdge;
using fem::geom::RegionElement;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::RegionMethod;
using fem::geom::SweepKind;
using fem::geom::SweepShape;
using fem::geom::Vec3;
using fem::mesher::MeshProgress;
using fem::mesher::meshSweeps;
using fem::mesher::SweepConflict;
using fem::mesher::SweepItem;
using fem::mesher::SweepLeftOut;
using fem::mesher::SweepMesh;
using fem::mesher::SweepOptions;
using fem::mesher::detail::FaceId;
using fem::mesher::detail::meshPlan;
using fem::mesher::detail::PlannedItem;
using fem::mesher::detail::PointPlace;
using fem::mesher::detail::SweepPlan;
using fem::mesher::detail::SweepVolume;

constexpr double kPi = std::numbers::pi;
constexpr double kTol = 1e-9;

// ---- the shapes

RegionLoop polygon(const std::vector<Vec3>& points)
{
    RegionLoop loop;
    for (std::size_t i = 0; i < points.size(); ++i) {
        loop.push_back(RegionEdge{
            .shape = LineEntity{.start = points[i], .end = points[(i + 1) % points.size()]}});
    }
    return loop;
}

RegionLoop circle(const Vec3& center, double radius)
{
    return {RegionEdge{.shape = CircleEntity{.center = center, .radius = radius}}};
}

// Virtual faces: 0 the start, 1 the end, 2 + k the walls (as regionSweep).
void numberFaces(SweepShape& shape)
{
    fem::geom::orientLoops(shape.section);
    const bool full = shape.fullTurn();
    shape.startFace = full ? -1 : 0;
    shape.endFace = full ? -1 : 1;
    int face = 2;
    for (const RegionLoop& loop : shape.section.loops) {
        auto& walls = shape.walls.emplace_back();
        for (std::size_t e = 0; e < loop.size(); ++e) {
            walls.push_back({.parts = {{.face = face++}}});
        }
    }
}

SweepShape extrusion(std::vector<RegionLoop> loops, const Vec3& normal, const Vec3& vector)
{
    SweepShape shape;
    shape.section = RegionEntity{.normal = normal, .loops = std::move(loops)};
    shape.vector = vector;
    numberFaces(shape);
    return shape;
}

// About the Z axis from the half plane y = 0, x >= 0, that leaves along +Y.
SweepShape revolution(std::vector<RegionLoop> loops, double angle)
{
    SweepShape shape;
    shape.kind = SweepKind::Revolution;
    shape.section = RegionEntity{.normal = Vec3::UnitY(), .loops = std::move(loops)};
    shape.angle = angle;
    numberFaces(shape);
    return shape;
}

RegionLoop rectangleXZ(double x0, double z0, double x1, double z1)
{
    return polygon({{x0, 0, z0}, {x1, 0, z0}, {x1, 0, z1}, {x0, 0, z1}});
}

// The box from `low` to `high` swept along the axis `along`, one way or the
// other. Its walls: 2 + k as the loop goes.
SweepShape box(const Vec3& low, const Vec3& high, int along = 2, bool back = false)
{
    const Vec3 size = high - low;
    const int u = (along + 1) % 3;
    const int v = (along + 2) % 3;
    const Vec3 du = size[u] * Vec3::Unit(u);
    const Vec3 dv = size[v] * Vec3::Unit(v);
    const Vec3 dw = size[along] * Vec3::Unit(along);
    const Vec3 from = back ? Vec3(low + dw) : low;
    const double sign = back ? -1.0 : 1.0;
    return extrusion({polygon({from, from + du, from + du + dv, from + dv})},
                     sign * Vec3::Unit(along), sign * dw);
}

SweepItem item(int id, std::vector<SweepShape> modes, double size,
               RegionElement element = RegionElement::Quad,
               RegionMethod method = RegionMethod::Free)
{
    for (SweepShape& mode : modes) {
        mode.section.mesh.element = element;
        mode.section.mesh.method = method;
    }
    return {
        .id = EntityId{static_cast<std::uint32_t>(id)}, .modes = std::move(modes), .size = size};
}

std::vector<SweepShape> threeWays(const Vec3& low, const Vec3& high)
{
    std::vector<SweepShape> modes{box(low, high, 0), box(low, high, 1), box(low, high, 2)};
    std::ranges::stable_sort(modes, {}, [](const SweepShape& s) { return s.vector.norm(); });
    return modes;
}

// ---- hand-made plans

std::vector<double> fractions(int n)
{
    std::vector<double> at;
    for (int k = 0; k <= n; ++k) {
        at.push_back(static_cast<double>(k) / n);
    }
    return at;
}

// Every item meshes its own section, with segments(item, loop, edge) and
// layers(item) even divisions.
SweepPlan planOf(const std::vector<SweepItem>& items,
                 const std::function<int(std::size_t, std::size_t, std::size_t)>& segments,
                 const std::function<int(std::size_t)>& layers)
{
    SweepPlan plan;
    for (std::size_t i = 0; i < items.size(); ++i) {
        const SweepShape& shape = items[i].modes.front();
        plan.volumes.emplace_back(shape, kTol);
        PlannedItem planned;
        planned.element = shape.section.mesh.element;
        planned.sectionClass = i;
        planned.levels = fractions(layers(i));
        for (std::size_t l = 0; l < shape.section.loops.size(); ++l) {
            auto& loop = planned.edges.emplace_back();
            for (std::size_t e = 0; e < shape.section.loops[l].size(); ++e) {
                loop.push_back(fractions(segments(i, l, e)));
            }
        }
        plan.items.push_back(std::move(planned));
        plan.order.push_back(i);
    }
    return plan;
}

SweepMesh meshed(const std::vector<SweepItem>& items, const SweepPlan& plan)
{
    auto mesh = meshPlan(items, plan, {.tolerance = kTol});
    REQUIRE(mesh.has_value());
    return *mesh;
}

SweepMesh meshed(const std::vector<SweepItem>& items)
{
    auto mesh = meshSweeps(items, {.tolerance = kTol});
    REQUIRE(mesh.has_value());
    CHECK(mesh->leftOut.empty());
    CHECK(mesh->summaries.size() == items.size());
    return *mesh;
}

// ---- the checker of NFR-026-03

using FaceKey = std::array<std::int32_t, 4>;

std::vector<std::int32_t> faceNodes(const SweepMesh& mesh, std::size_t element, std::size_t local)
{
    const auto family = fem::core::elementTypeInfo(mesh.types[element]).family;
    const auto& face = fem::core::elementFaces(family)[local];
    std::vector<std::int32_t> nodes;
    nodes.reserve(face.vertexCount);
    for (std::size_t k = 0; k < face.vertexCount; ++k) {
        nodes.push_back(mesh.connectivity[mesh.offsets[element] + face.vertices.at(k)]);
    }
    return nodes;
}

// The integral of x . n over the bilinear face (exact with 2 x 2 points), and
// its vector area.
std::pair<double, Vec3> fluxOf(const SweepMesh& mesh, const std::vector<std::int32_t>& nodes,
                               const Vec3& origin)
{
    std::vector<Vec3> p;
    p.reserve(nodes.size());
    for (const std::int32_t n : nodes) {
        p.emplace_back(mesh.nodes[static_cast<std::size_t>(n)] - origin);
    }
    if (p.size() == 3) {
        const Vec3 area = 0.5 * (p[1] - p[0]).cross(p[2] - p[0]);
        return {p[0].dot(area), area};
    }
    double flux = 0.0;
    Vec3 area = Vec3::Zero();
    for (const double u : {0.5 - (0.5 / std::numbers::sqrt3), 0.5 + (0.5 / std::numbers::sqrt3)}) {
        for (const double v :
             {0.5 - (0.5 / std::numbers::sqrt3), 0.5 + (0.5 / std::numbers::sqrt3)}) {
            const Vec3 x = ((1 - u) * (1 - v) * p[0]) + (u * (1 - v) * p[1]) + (u * v * p[2]) +
                           ((1 - u) * v * p[3]);
            const Vec3 xu = ((1 - v) * (p[1] - p[0])) + (v * (p[2] - p[3]));
            const Vec3 xv = ((1 - u) * (p[3] - p[0])) + (u * (p[2] - p[1]));
            flux += 0.25 * x.dot(xu.cross(xv));
            area += 0.25 * xu.cross(xv);
        }
    }
    return {flux, area};
}

// NOLINTNEXTLINE(bugprone-exception-escape): only allocation failures can escape.
struct Checked
{
    double volume = 0.0;
    std::size_t outer = 0;                    // element faces of a single element
    std::set<std::int32_t> outerNodes;        //
    std::map<std::pair<int, int>, Vec3> area; // the vector area by (item, face)
    std::map<ElementType, int> types;
};

Checked check(const SweepMesh& mesh)
{
    Checked out;
    const std::size_t count = mesh.types.size();
    REQUIRE(mesh.offsets.size() == count + 1);
    REQUIRE(mesh.offsets.back() == mesh.connectivity.size());
    REQUIRE(static_cast<std::size_t>(mesh.firstElement.back()) == count);

    std::vector<int> uses(mesh.nodes.size(), 0);
    std::map<FaceKey, int> faces;
    int badTypes = 0;
    int badElements = 0;
    int repeated = 0;
    // Per item, its own outer faces.
    std::map<std::pair<std::size_t, FaceKey>, int> ofItem;
    std::vector<std::size_t> itemOf(count);
    for (std::size_t i = 0; i + 1 < mesh.firstElement.size(); ++i) {
        for (auto e = mesh.firstElement[i]; e < mesh.firstElement[i + 1]; ++e) {
            itemOf[static_cast<std::size_t>(e)] = i;
        }
    }
    const auto keyOf = [&](std::size_t e, std::size_t local) {
        FaceKey key{-1, -1, -1, -1};
        const auto nodes = faceNodes(mesh, e, local);
        std::ranges::copy(nodes, key.begin());
        std::ranges::sort(key);
        return key;
    };
    for (std::size_t e = 0; e < count; ++e) {
        const auto& info = fem::core::elementTypeInfo(mesh.types[e]);
        ++out.types[mesh.types[e]];
        const std::span nodes(mesh.connectivity.data() + mesh.offsets[e],
                              mesh.offsets[e + 1] - mesh.offsets[e]);
        badTypes += info.dimension == 3 && static_cast<int>(nodes.size()) == info.nodeCount ? 0 : 1;
        std::vector<fem::mesher::detail::QVec3> corners;
        for (const std::int32_t n : nodes) {
            ++uses[static_cast<std::size_t>(n)];
            corners.push_back(mesh.nodes[static_cast<std::size_t>(n)]);
        }
        repeated +=
            std::set<std::int32_t>(nodes.begin(), nodes.end()).size() == nodes.size() ? 0 : 1;
        const double jacobian =
            fem::mesher::detail::cornerQuality(info.family, corners, nullptr).scaledJacobian;
        double volume = 0.0;
        for (std::size_t f = 0; f < fem::core::elementFaces(info.family).size(); ++f) {
            volume += fluxOf(mesh, faceNodes(mesh, e, f), corners.front()).first / 3.0;
            ++faces[keyOf(e, f)];
            ++ofItem[{itemOf[e], keyOf(e, f)}];
        }
        badElements += jacobian > 0.0 && volume > 0.0 ? 0 : 1;
        out.volume += volume;
    }
    CHECK(badTypes == 0);
    CHECK(badElements == 0);
    CHECK(repeated == 0);
    CHECK(std::ranges::count(uses, 0) == 0);
    CHECK(std::ranges::count_if(faces, [](const auto& f) { return f.second > 2; }) == 0);
    for (const auto& [key, n] : faces) {
        if (n == 1) {
            ++out.outer;
            for (const std::int32_t node : key) {
                if (node >= 0) {
                    out.outerNodes.insert(node);
                }
            }
        }
    }
    // No two nodes in one place.
    fem::mesher::detail::Merge merge(mesh.nodes.size());
    fem::mesher::detail::mergeClose(
        mesh.nodes.size(), [&](std::size_t i) { return mesh.nodes[i]; }, 1e-6, merge);
    std::size_t doubled = 0;
    for (std::size_t n = 0; n < mesh.nodes.size(); ++n) {
        doubled += merge.root(static_cast<std::int32_t>(n)) == static_cast<std::int32_t>(n) ? 0 : 1;
    }
    CHECK(doubled == 0);
    // The faces of the items: each outer element face of the item once.
    std::map<std::pair<std::size_t, FaceKey>, int> listed;
    for (const auto& face : mesh.faces) {
        CHECK(std::ranges::is_sorted(face.elements));
        Vec3 area = Vec3::Zero();
        for (const auto& [e, local] : face.elements) {
            const auto element = static_cast<std::size_t>(e);
            REQUIRE(itemOf[element] == face.item);
            ++listed[{face.item, keyOf(element, local)}];
            area += fluxOf(mesh, faceNodes(mesh, element, local), Vec3::Zero()).second;
        }
        CHECK(out.area.emplace(std::pair{static_cast<int>(face.item), face.face}, area).second);
    }
    std::erase_if(ofItem, [](const auto& f) { return f.second != 1; });
    CHECK(listed == ofItem);
    return out;
}

// Every node of the outer faces is on the surface (REQ-026-07).
void checkOn(const SweepMesh& mesh, const Checked& checked, const SweepShape& shape)
{
    const SweepVolume volume(shape, kTol);
    CHECK(std::ranges::count_if(checked.outerNodes, [&](std::int32_t n) {
              return volume.place(mesh.nodes[static_cast<std::size_t>(n)]) != PointPlace::On;
          }) == 0);
}

bool sameMesh(const SweepMesh& a, const SweepMesh& b)
{
    const auto faces = [](const SweepMesh& mesh) {
        std::vector<
            std::tuple<std::size_t, int, std::vector<std::pair<std::int32_t, std::uint8_t>>>>
            out;
        out.reserve(mesh.faces.size());
        for (const auto& f : mesh.faces) {
            out.emplace_back(f.item, f.face, f.elements);
        }
        return out;
    };
    return a.nodes == b.nodes && a.types == b.types && a.connectivity == b.connectivity &&
           a.offsets == b.offsets && a.firstElement == b.firstElement && faces(a) == faces(b);
}

} // namespace

TEST_CASE("sweep mesher: a structured block has the nodes and faces expected",
          "[mesher][sweep][REQ-026-06][REQ-026-07]")
{
    const std::vector items{
        item(7, {box({1, 2, 3}, {5, 5, 5})}, 1.0, RegionElement::Quad, RegionMethod::Structured)};
    // 4 x 3 x 2 elements.
    const auto plan = planOf(
        items, [](auto, auto, std::size_t e) { return e % 2 == 0 ? 4 : 3; },
        [](auto) { return 2; });
    const SweepMesh mesh = meshed(items, plan);
    const Checked checked = check(mesh);
    CHECK(mesh.nodes.size() == 60);
    CHECK(checked.types == std::map<ElementType, int>{{ElementType::Hex8, 24}});
    CHECK(checked.volume == Approx(24.0).epsilon(1e-12));
    CHECK(checked.outer == 52);
    checkOn(mesh, checked, items.front().modes.front());
    // Outward, face by face: start, end, y = 2, x = 5, y = 5, x = 1.
    const std::array<Vec3, 6> areas = {Vec3(0, 0, -12), Vec3(0, 0, 12), Vec3(0, -8, 0),
                                       Vec3(6, 0, 0),   Vec3(0, 8, 0),  Vec3(-6, 0, 0)};
    REQUIRE(checked.area.size() == 6);
    for (int f = 0; f < 6; ++f) {
        CHECK((checked.area.at({0, f}) - areas.at(static_cast<std::size_t>(f))).norm() < 1e-12);
    }
    REQUIRE(mesh.summaries.size() == 1);
    const auto& summary = mesh.summaries.front();
    CHECK(summary.id == EntityId{7});
    CHECK(summary.layers == 2);
    CHECK(summary.section == RegionMethod::Structured);
    CHECK(summary.elementsByType.at(static_cast<std::size_t>(ElementType::Hex8)) == 24);
    CHECK(summary.minQuality == Approx(1.0));
}

TEST_CASE("sweep mesher: a structured triangle, and a fall back to the free mesh",
          "[mesher][sweep][REQ-026-06]")
{
    std::vector items{
        item(1, {extrusion({polygon({{0, 0, 0}, {4, 0, 0}, {0, 4, 0}})}, Vec3::UnitZ(), {0, 0, 1})},
             1.0, RegionElement::Quad, RegionMethod::Structured)};
    const auto even = planOf(items, [](auto, auto, auto) { return 4; }, [](auto) { return 1; });
    const SweepMesh mesh = meshed(items, even);
    const Checked checked = check(mesh);
    // Three sides: a row of 4 triangles at the apex, the others quadrilaterals.
    CHECK(checked.types ==
          std::map<ElementType, int>{{ElementType::Hex8, 12}, {ElementType::Wedge6, 4}});
    CHECK(checked.volume == Approx(8.0).epsilon(1e-12));
    CHECK(mesh.summaries.front().section == RegionMethod::Structured);
    // The sides at the apex with different numbers: free, and with an odd
    // border in triangles.
    const auto odd = planOf(
        items, [](auto, auto, std::size_t e) { return static_cast<int>(3 + e); },
        [](auto) { return 1; });
    const SweepMesh fallback = meshed(items, odd);
    const Checked other = check(fallback);
    CHECK(other.volume == Approx(8.0).epsilon(1e-12));
    CHECK(fallback.summaries.front().section == RegionMethod::Free);
    checkOn(fallback, other, items.front().modes.front());
}

TEST_CASE("sweep mesher: extrusions with holes, prisms, oblique, planar volumes exact",
          "[mesher][sweep][REQ-026-06][REQ-026-07][NFR-026-02]")
{
    const RegionElement element = GENERATE(RegionElement::Quad, RegionElement::Tri);
    // An L of area 12 with a square hole of 1, far from the origin and tilted.
    const Eigen::AngleAxisd turn(0.7, Vec3(1, 2, 3).normalized());
    const auto at = [&](double x, double y) {
        return Vec3(Vec3(100, -50, 20) + turn * Vec3(x, y, 0));
    };
    const std::vector<RegionLoop> loops{
        polygon({at(0, 0), at(4, 0), at(4, 2), at(2, 2), at(2, 4), at(0, 4)}),
        polygon({at(0.5, 0.5), at(0.5, 1.5), at(1.5, 1.5), at(1.5, 0.5)})};
    const Vec3 normal = turn * Vec3::UnitZ();
    const Vec3 vector = turn * Vec3(0.6, -0.4, 1.5); // oblique, 1.5 high
    const std::vector items{item(1, {extrusion(loops, normal, vector)}, 0.5, element)};
    const auto plan = planOf(
        items, [](auto, std::size_t l, auto) { return l == 0 ? 6 : 2; }, [](auto) { return 3; });
    const SweepMesh mesh = meshed(items, plan);
    const Checked checked = check(mesh);
    CHECK(checked.volume == Approx(11.0 * 1.5).epsilon(1e-10));
    CHECK(checked.types.size() == 1);
    CHECK(checked.types.contains(element == RegionElement::Quad ? ElementType::Hex8
                                                                : ElementType::Wedge6));
    checkOn(mesh, checked, items.front().modes.front());
    CHECK((checked.area.at({0, 0}) + (11.0 * normal)).norm() < 1e-9);
    CHECK(checked.area.size() == 2 + 6 + 4);
    CHECK(mesh.summaries.front().minQuality > 0.1);
}

TEST_CASE("sweep mesher: a cylinder by extrusion is the prism of its nodes",
          "[mesher][sweep][REQ-026-07][NFR-026-02]")
{
    const std::vector items{
        item(1, {extrusion({circle({0, 0, 0}, 2.0)}, Vec3::UnitZ(), {0, 0, 3})}, 1.0)};
    double before = 0.0;
    for (const int n : {16, 32, 64}) {
        const auto plan =
            planOf(items, [&](auto, auto, auto) { return n; }, [](auto) { return 2; });
        const SweepMesh mesh = meshed(items, plan);
        const Checked checked = check(mesh);
        // n / 2 R^2 sin(2 pi / n) h.
        CHECK(checked.volume ==
              Approx(n / 2.0 * 4.0 * std::sin(2.0 * kPi / n) * 3.0).epsilon(1e-10));
        checkOn(mesh, checked, items.front().modes.front());
        const double error = (12.0 * kPi) - checked.volume;
        if (before > 0.0) {
            CHECK(before / error == Approx(4.0).epsilon(0.05));
        }
        before = error;
    }
}

TEST_CASE("sweep mesher: a full turn closes on its first nodes", "[mesher][sweep][REQ-026-09]")
{
    const std::vector items{item(1, {revolution({rectangleXZ(1, 0, 2, 1)}, 2.0 * kPi)}, 0.5,
                                 RegionElement::Quad, RegionMethod::Structured)};
    const auto plan = planOf(items, [](auto, auto, auto) { return 2; }, [](auto) { return 12; });
    const SweepMesh mesh = meshed(items, plan);
    const Checked checked = check(mesh);
    CHECK(mesh.nodes.size() == 108);
    CHECK(checked.types == std::map<ElementType, int>{{ElementType::Hex8, 48}});
    // The ring of 12 sides: 12 / 2 (4 - 1) sin 30.
    CHECK(checked.volume == Approx(9.0).epsilon(1e-12));
    CHECK(checked.outer == 96);
    CHECK(checked.area.size() == 4); // no caps
    checkOn(mesh, checked, items.front().modes.front());
    CHECK(mesh.summaries.front().kind == SweepKind::Revolution);
}

TEST_CASE("sweep mesher: a solid cylinder by revolution has prisms on its axis",
          "[mesher][sweep][REQ-026-10]")
{
    const double angle = GENERATE(2.0 * kPi, kPi);
    const int layers = 12;
    const std::vector items{item(1, {revolution({rectangleXZ(0, 0, 1, 3)}, angle)}, 0.5,
                                 RegionElement::Quad, RegionMethod::Structured)};
    // Two across the radius, three along the axis, whichever edge is which.
    const auto& loop = items.front().modes.front().section.loops.front();
    const auto plan = planOf(
        items,
        [&](auto, auto, std::size_t e) {
            const auto& line = std::get<LineEntity>(loop[e].shape);
            return std::abs(line.start.z() - line.end.z()) > 1.0 ? 3 : 2;
        },
        [&](auto) { return layers; });
    const SweepMesh mesh = meshed(items, plan);
    const Checked checked = check(mesh);
    const bool full = angle > 4.0;
    CHECK(checked.types == std::map<ElementType, int>{{ElementType::Hex8, 3 * layers},
                                                      {ElementType::Wedge6, 3 * layers}});
    CHECK(mesh.nodes.size() == 4 + (8 * static_cast<std::size_t>(full ? layers : layers + 1)));
    CHECK(checked.volume == Approx(layers / 2.0 * std::sin(angle / layers) * 3.0).epsilon(1e-12));
    CHECK(checked.area.size() == (full ? 3 : 5)); // no wall on the axis
    checkOn(mesh, checked, items.front().modes.front());
}

TEST_CASE("sweep mesher: a cone and a sphere have pyramids and tetrahedra at the axis",
          "[mesher][sweep][REQ-026-10][NFR-026-02]")
{
    const RegionElement element = GENERATE(RegionElement::Quad, RegionElement::Tri);
    const bool sphere = GENERATE(false, true);
    SweepShape shape;
    double exact = 0.0;
    if (sphere) {
        // The half disc: the arc from (0, 0, -1) to (0, 0, 1) through +X.
        const Vec3 low(0, 0, -1);
        const Vec3 high(0, 0, 1);
        RegionLoop loop;
        for (const double start : {0.0, kPi / 2, kPi, 3 * kPi / 2}) {
            // Whatever the axes of the plane are, the quarters with x > 0.
            const fem::geom::PlaneFrame frame = fem::geom::planeFrame(-Vec3::UnitY());
            const Vec3 middle =
                (std::cos(start + (kPi / 4)) * frame.x) + (std::sin(start + (kPi / 4)) * frame.y);
            if (middle.x() > 0.0) {
                loop.push_back(RegionEdge{.shape = ArcEntity{.center = Vec3::Zero(),
                                                             .radius = 1.0,
                                                             .normal = -Vec3::UnitY(),
                                                             .startAngle = start,
                                                             .endAngle = start + (kPi / 2)}});
            }
        }
        REQUIRE(loop.size() == 2);
        // In the order of the walk: the lower quarter first.
        const auto startZ = [](const RegionEdge& e) {
            const auto& arc = std::get<ArcEntity>(e.shape);
            const auto frame = fem::geom::planeFrame(arc.normal);
            return (std::cos(arc.startAngle) * frame.x + std::sin(arc.startAngle) * frame.y).z();
        };
        if (startZ(loop[0]) > startZ(loop[1])) {
            std::swap(loop[0], loop[1]);
        }
        REQUIRE(startZ(loop[0]) == Approx(-1.0));
        loop.push_back(RegionEdge{.shape = LineEntity{.start = high, .end = low}});
        shape = revolution({loop}, 2.0 * kPi);
        exact = 4.0 / 3.0 * kPi;
    } else {
        shape = revolution({polygon({{0, 0, 0}, {1, 0, 0}, {0, 0, 1}})}, 2.0 * kPi);
        exact = kPi / 3.0;
    }
    const std::vector items{item(1, {shape}, 0.25, element)};
    double before = 0.0;
    for (const int n : {4, 8}) {
        const auto plan =
            planOf(items, [&](auto, auto, auto) { return n; }, [&](auto) { return 4 * n; });
        const SweepMesh mesh = meshed(items, plan);
        const Checked checked = check(mesh);
        checkOn(mesh, checked, shape);
        // The axis has the nodes of its edge, once each.
        const auto onAxis = std::ranges::count_if(
            mesh.nodes, [](const Vec3& p) { return std::hypot(p.x(), p.y()) < 1e-9; });
        CHECK(onAxis == n + 1);
        CHECK((mesh.nodes.size() - static_cast<std::size_t>(n + 1)) %
                  static_cast<std::size_t>(4 * n) ==
              0);
        if (element == RegionElement::Tri) {
            CHECK(checked.types.contains(ElementType::Tet4));
            CHECK(checked.types.contains(ElementType::Pyramid5));
            // A tetrahedron per edge on the axis and layer.
            CHECK(checked.types.at(ElementType::Tet4) == n * 4 * n);
        }
        const double error = exact - checked.volume;
        CHECK(error > 0.0);
        if (before > 0.0) {
            CHECK(before / error == Approx(4.0).epsilon(0.1));
        }
        before = error;
    }
}

TEST_CASE("sweep mesher: a quadrilateral with one node on the axis is split",
          "[mesher][sweep][REQ-026-10]")
{
    // A square standing on its corner, that touches the axis there.
    const std::vector items{
        item(1, {revolution({polygon({{0, 0, 0}, {1, 0, -1}, {2, 0, 0}, {1, 0, 1}})}, kPi)}, 1.0,
             RegionElement::Quad, RegionMethod::Structured)};
    const auto plan = planOf(items, [](auto, auto, auto) { return 2; }, [](auto) { return 8; });
    const SweepMesh mesh = meshed(items, plan);
    const Checked checked = check(mesh);
    // Four squares, one of them cut in two pyramids.
    CHECK(checked.types ==
          std::map<ElementType, int>{{ElementType::Hex8, 3 * 8}, {ElementType::Pyramid5, 2 * 8}});
    CHECK(mesh.nodes.size() == 1 + (8 * 9));
    checkOn(mesh, checked, items.front().modes.front());
}

TEST_CASE("sweep mesher: the levels of the plan and the parts of a wall",
          "[mesher][sweep][REQ-026-08]")
{
    SweepShape shape = box({0, 0, 0}, {1, 1, 10});
    // The wall y = 0 in two faces, the lower one the same as the wall x = 1.
    shape.walls[0][0].parts = {{.face = 3, .from = 0.0, .to = 0.4}, {.face = 9, .from = 0.4}};
    const std::vector items{item(1, {shape}, 1.0)};
    auto plan = planOf(items, [](auto, auto, auto) { return 2; }, [](auto) { return 1; });
    plan.items[0].levels = {0.0, 0.1, 0.4, 1.0};
    const SweepMesh mesh = meshed(items, plan);
    const Checked checked = check(mesh);
    std::set<double> levels;
    for (const Vec3& p : mesh.nodes) {
        levels.insert(p.z());
    }
    CHECK(levels == std::set<double>{0.0, 1.0, 4.0, 10.0});
    CHECK((checked.area.at({0, 3}) - Vec3(10, -4, 0)).norm() < 1e-12);
    CHECK((checked.area.at({0, 9}) - Vec3(0, -6, 0)).norm() < 1e-12);
    CHECK(checked.volume == Approx(10.0).epsilon(1e-12));
}

TEST_CASE("sweep mesher: a cap as the section, either way round", "[mesher][sweep][REQ-026-13]")
{
    // The second box stands on the first; it sweeps away from it or into it.
    const bool back = GENERATE(false, true);
    const std::vector items{item(1, {box({0, 0, 0}, {2, 2, 1})}, 0.5),
                            item(2, {box({0, 0, 1}, {2, 2, 4}, 2, back)}, 0.5)};
    auto plan = planOf(
        items, [](auto, auto, auto) { return 4; }, [](std::size_t i) { return i == 0 ? 2 : 3; });
    plan.items[1].section = PlannedItem::Section::Cap;
    plan.items[1].source = 0;
    plan.items[1].sourceFace = {.kind = FaceId::Kind::End};
    plan.items[1].ownEnd = back;
    plan.contacts = {{.first = 0,
                      .firstFace = {.kind = FaceId::Kind::End},
                      .second = 1,
                      .secondFace = {.kind = back ? FaceId::Kind::End : FaceId::Kind::Start}}};
    const SweepMesh mesh = meshed(items, plan);
    const Checked checked = check(mesh);
    CHECK(checked.volume == Approx(16.0).epsilon(1e-12));
    // The two caps and the walls only: nothing left between the boxes.
    const std::size_t cells = static_cast<std::size_t>(mesh.firstElement[1]) / 2;
    CHECK(checked.outer == (2 * cells) + std::size_t{80});
    CHECK((checked.area.at({1, back ? 1 : 0}) - Vec3(0, 0, -4)).norm() < 1e-12);
    CHECK((checked.area.at({1, back ? 0 : 1}) - Vec3(0, 0, 4)).norm() < 1e-12);
}

TEST_CASE("sweep mesher: a wall as the section", "[mesher][sweep][REQ-026-13][REQ-026-14]")
{
    // The box at x > 2 swept along +X from the wall x = 2, or back into it.
    const bool back = GENERATE(false, true);
    const std::vector items{item(1, {box({0, 0, 0}, {2, 2, 1})}, 0.5),
                            item(2, {box({2, 0, 0}, {5, 2, 1}, 0, back)}, 0.5)};
    auto plan = planOf(
        items, [](std::size_t i, auto, std::size_t e) { return i == 0 ? 4 : (e % 2 == 0 ? 4 : 2); },
        [](std::size_t i) { return i == 0 ? 2 : 3; });
    plan.items[1].section = PlannedItem::Section::Wall;
    plan.items[1].source = 0;
    plan.items[1].sourceFace = {.kind = FaceId::Kind::Wall, .loop = 0, .edge = 1};
    plan.items[1].ownEnd = back;
    // The edges of the section along y have 4, along z 2.
    const auto& loop = items[1].modes[0].section.loops[0];
    for (std::size_t e = 0; e < 4; ++e) {
        const auto& line = std::get<LineEntity>(loop[e].shape);
        plan.items[1].edges[0][e] =
            fractions(std::abs(line.start.y() - line.end.y()) > 1.0 ? 4 : 2);
    }
    plan.contacts = {{.first = 0,
                      .firstFace = {.kind = FaceId::Kind::Wall, .loop = 0, .edge = 1},
                      .second = 1,
                      .secondFace = {.kind = back ? FaceId::Kind::End : FaceId::Kind::Start}}};
    const SweepMesh mesh = meshed(items, plan);
    const Checked checked = check(mesh);
    CHECK(checked.volume == Approx(10.0).epsilon(1e-12));
    CHECK(mesh.firstElement[2] - mesh.firstElement[1] == 4 * 2 * 3);
    CHECK(mesh.summaries[1].section == RegionMethod::Structured);

    SECTION("a plan that does not agree is a conflict of modes")
    {
        plan.items[1].edges[0][0] = fractions(3);
        const auto refused = meshPlan(items, plan, {.tolerance = kTol});
        REQUIRE_FALSE(refused.has_value());
        REQUIRE(refused.error().conflicts.size() == 1);
        const SweepConflict& conflict = refused.error().conflicts.front();
        CHECK(conflict.kind == SweepConflict::Kind::Modes);
        CHECK(conflict.first == EntityId{1});
        CHECK(conflict.second == EntityId{2});
        CHECK(conflict.at.y() >= 0.0);
        CHECK(conflict.at.y() <= 2.0);
    }
    SECTION("nor are common faces whose nodes differ")
    {
        plan.items[1].section = PlannedItem::Section::Own;
        for (auto& edge : plan.items[1].edges[0]) {
            edge = fractions(6);
        }
        const auto refused = meshPlan(items, plan, {.tolerance = kTol});
        REQUIRE_FALSE(refused.has_value());
        REQUIRE(refused.error().conflicts.size() == 1);
        CHECK(refused.error().conflicts.front().kind == SweepConflict::Kind::Modes);
        CHECK(refused.error().conflicts.front().at.x() == Approx(2.0));
    }
}

TEST_CASE("sweep mesher: a disc from the wall of a revolution",
          "[mesher][sweep][REQ-026-10][REQ-026-13]")
{
    // A cylinder about Z whose top disc, a wall of the revolution, is the
    // section of the cylinder extruded on it: triangles at the centre.
    const std::vector items{
        item(1, {revolution({rectangleXZ(0, 0, 1, 1)}, 2.0 * kPi)}, 0.5, RegionElement::Quad,
             RegionMethod::Structured),
        item(2, {extrusion({circle({0, 0, 1}, 1.0)}, Vec3::UnitZ(), {0, 0, 2})}, 0.5)};
    const auto& loop = items[0].modes[0].section.loops[0];
    int top = -1;
    for (std::size_t e = 0; e < 4; ++e) {
        const auto& line = std::get<LineEntity>(loop[e].shape);
        top = line.start.z() == 1.0 && line.end.z() == 1.0 ? static_cast<int>(e) : top;
    }
    REQUIRE(top >= 0);
    auto plan = planOf(
        items, [](std::size_t i, auto, auto) { return i == 0 ? 2 : 12; },
        [](std::size_t i) { return i == 0 ? 12 : 4; });
    const FaceId wall{.kind = FaceId::Kind::Wall, .loop = 0, .edge = top};
    plan.items[1].section = PlannedItem::Section::Wall;
    plan.items[1].source = 0;
    plan.items[1].sourceFace = wall;
    plan.contacts = {
        {.first = 0, .firstFace = wall, .second = 1, .secondFace = {.kind = FaceId::Kind::Start}}};
    const SweepMesh mesh = meshed(items, plan);
    const Checked checked = check(mesh);
    CHECK(checked.volume == Approx(12 / 2.0 * 0.5 * 3.0).epsilon(1e-12));
    CHECK(mesh.summaries[1].elementsByType.at(static_cast<std::size_t>(ElementType::Wedge6)) ==
          12 * 4);
    CHECK(mesh.summaries[1].elementsByType.at(static_cast<std::size_t>(ElementType::Hex8)) ==
          12 * 4);
}

TEST_CASE("sweep mesher: an item without a mesh stays out, its neighbour stays in",
          "[mesher][sweep][REQ-026-11]")
{
    const std::vector items{
        // More than half a turn in one layer: turned inside out.
        item(1, {revolution({rectangleXZ(1, 0, 2, 1)}, 1.2 * kPi)}, 0.5),
        item(2, {box({5, 5, 0}, {6, 6, 1})}, 0.5, RegionElement::Quad, RegionMethod::Structured),
        // A circle of two segments has no area.
        item(3, {extrusion({circle({10, 0, 0}, 1.0)}, Vec3::UnitZ(), {0, 0, 1})}, 0.5)};
    const auto plan = planOf(items, [](auto, auto, auto) { return 2; }, [](auto) { return 1; });
    const SweepMesh mesh = meshed(items, plan);
    CHECK(mesh.leftOut ==
          std::vector<std::pair<EntityId, SweepLeftOut>>{
              {EntityId{1}, SweepLeftOut::Inverted}, {EntityId{3}, SweepLeftOut::SectionFailed}});
    REQUIRE(mesh.summaries.size() == 1);
    CHECK(mesh.summaries.front().id == EntityId{2});
    CHECK(mesh.firstElement == std::vector<std::int32_t>{0, 0, 4, 4});
    const Checked checked = check(mesh);
    CHECK(checked.volume == Approx(1.0).epsilon(1e-12));
    for (const auto& face : mesh.faces) {
        CHECK(face.item == 1);
    }
}

// ---- through the planner

TEST_CASE("sweep mesher: one item from its size", "[mesher][sweep][REQ-026-06][REQ-026-08]")
{
    SECTION("graded layers")
    {
        auto graded = item(1, {box({0, 0, 0}, {1, 1, 7})}, 0.5);
        graded.layers = {
            .count = 3, .grading = fem::geom::LayerOptions::Grading::Start, .ratio = 4};
        const SweepMesh mesh = meshed({graded});
        const Checked checked = check(mesh);
        CHECK(checked.volume == Approx(7.0).epsilon(1e-10));
        // 1, 2 and 4 of 7.
        std::vector<double> levels;
        for (const Vec3& p : mesh.nodes) {
            if (std::ranges::none_of(levels,
                                     [&](double z) { return std::abs(z - p.z()) < 1e-9; })) {
                levels.push_back(p.z());
            }
        }
        std::ranges::sort(levels);
        REQUIRE(levels.size() == 4);
        CHECK(levels[1] == Approx(1.0));
        CHECK(levels[2] == Approx(3.0));
    }
    SECTION("a tube by revolution")
    {
        const SweepMesh mesh =
            meshed({item(1, {revolution({rectangleXZ(1, 0, 2, 1)}, 2 * kPi)}, 0.3)});
        const Checked checked = check(mesh);
        CHECK(mesh.summaries.front().layers == 42); // 4 pi / 0.3 = 41.9
        CHECK(checked.volume == Approx(21 * std::sin(2 * kPi / 42) * 3.0).epsilon(1e-10));
    }
    SECTION("a plate with a round hole in prisms")
    {
        const auto shape = extrusion(
            {polygon({{0, 0, 0}, {4, 0, 0}, {4, 4, 0}, {0, 4, 0}}), circle({2, 2, 0}, 1.0)},
            Vec3::UnitZ(), {0, 0, 1});
        const SweepMesh mesh = meshed({item(1, {shape}, 0.4, RegionElement::Tri)});
        const Checked checked = check(mesh);
        checkOn(mesh, checked, shape);
        CHECK(checked.types.size() == 1);
        CHECK(checked.types.contains(ElementType::Wedge6));
        CHECK(checked.volume == Approx(16.0 - kPi).epsilon(0.02));
        CHECK(checked.area.size() == 7);
    }
}

TEST_CASE("sweep mesher: two boxes with different sizes conform",
          "[mesher][sweep][REQ-026-13][REQ-026-14]")
{
    // Side by side along x (0), y (1), or one on the other (2).
    const int along = GENERATE(0, 1, 2);
    const RegionElement element = GENERATE(RegionElement::Quad, RegionElement::Tri);
    const Vec3 high(2, 1, 1.5);
    const Vec3 shift = high[along] * Vec3::Unit(along);
    const SweepMesh mesh = meshed({item(1, {box(Vec3::Zero(), high)}, 0.5, element),
                                   item(2, {box(shift, high + shift)}, 0.2)});
    const Checked checked = check(mesh);
    CHECK(checked.volume == Approx(6.0).epsilon(1e-10));
    // The outer faces of the mesh are the outside of the two together.
    Vec3 total = Vec3::Zero();
    for (const auto& [face, area] : checked.area) {
        total += area.cwiseAbs();
    }
    Vec3 expected(2 * 1.5, 4 * 1.5, 4.0); // twice the faces of one, across x, y, z
    expected *= 2.0;
    CHECK((total - expected).norm() < 1e-9);
}

TEST_CASE("sweep mesher: assemblies conform", "[mesher][sweep][REQ-026-13][NFR-026-03]")
{
    SECTION("2 x 2 x 2 blocks of any mode")
    {
        std::vector<SweepItem> items;
        for (int k = 0; k < 8; ++k) {
            const int level = k / 4;
            const Vec3 low(k % 2, (k / 2) % 2, level);
            items.push_back(item(k + 1, threeWays(low, low + Vec3::Ones()), k == 3 ? 0.25 : 0.5));
        }
        const SweepMesh mesh = meshed(items);
        CHECK(check(mesh).volume == Approx(8.0).epsilon(1e-10));
    }
    SECTION("a cylinder in four quarters, by extrusion or by revolution")
    {
        const bool turned = GENERATE(false, true);
        std::vector<SweepItem> items;
        for (int k = 0; k < 4; ++k) {
            const double a = k * kPi / 2;
            const Vec3 u(std::round(std::cos(a)), std::round(std::sin(a)), 0);
            const Vec3 v(-u.y(), u.x(), 0);
            SweepShape shape;
            if (turned) {
                shape.kind = SweepKind::Revolution;
                shape.section.normal = v;
                shape.section.loops = {
                    polygon({Vec3::Zero(), u, u + Vec3::UnitZ(), Vec3::UnitZ()})};
                shape.angle = kPi / 2;
                numberFaces(shape);
            } else {
                const RegionLoop loop{
                    RegionEdge{.shape = LineEntity{.start = Vec3::Zero(), .end = u}},
                    RegionEdge{.shape = ArcEntity{.center = Vec3::Zero(),
                                                  .radius = 1.0,
                                                  .startAngle = a,
                                                  .endAngle = a + (kPi / 2)}},
                    RegionEdge{.shape = LineEntity{.start = v, .end = Vec3::Zero()}}};
                shape = extrusion({loop}, Vec3::UnitZ(), Vec3::UnitZ());
            }
            items.push_back(item(k + 1, {shape}, 0.2 + (0.05 * k)));
        }
        const SweepMesh mesh = meshed(items);
        const Checked checked = check(mesh);
        CHECK(checked.volume < kPi);
        CHECK(checked.volume == Approx(kPi).epsilon(0.02));
        // Only one row of nodes on the axis.
        std::set<double> heights;
        int onAxis = 0;
        for (const Vec3& p : mesh.nodes) {
            if (std::hypot(p.x(), p.y()) < 1e-9) {
                ++onAxis;
                heights.insert(std::round(p.z() * 1e6));
            }
        }
        CHECK(onAxis == static_cast<int>(heights.size()));
    }
    SECTION("an L of two blocks, the second standing on a wall of the first")
    {
        const SweepMesh mesh = meshed({item(1, {box({0, 0, 0}, {1, 2, 3})}, 0.4),
                                       item(2, {box({1, 0, 0}, {4, 2, 3}, 0)}, 0.3)});
        CHECK(check(mesh).volume == Approx(24.0).epsilon(1e-10));
    }
    SECTION("a tube with its core")
    {
        const auto core = extrusion({circle({0, 0, 0}, 1.0)}, Vec3::UnitZ(), {0, 0, 2});
        const auto tube =
            extrusion({circle({0, 0, 0}, 2.0), circle({0, 0, 0}, 1.0)}, Vec3::UnitZ(), {0, 0, 2});
        const SweepMesh mesh = meshed({item(1, {tube}, 0.4), item(2, {core}, 0.5)});
        const Checked checked = check(mesh);
        CHECK(checked.volume == Approx(8.0 * kPi).epsilon(0.02));
        CHECK(checked.volume < 8.0 * kPi);
    }
    SECTION("blocks tied along an edge and at a corner")
    {
        const SweepMesh mesh = meshed({item(1, {box({0, 0, 0}, {1, 1, 1})}, 0.5),
                                       item(2, {box({1, 1, 0}, {2, 2, 1})}, 0.5),
                                       item(3, {box({2, 2, 1}, {3, 3, 2})}, 0.5)});
        const Checked checked = check(mesh); // no two nodes in one place
        CHECK(checked.volume == Approx(3.0).epsilon(1e-10));
    }
}

TEST_CASE("sweep mesher: random grids of boxes conform", "[mesher][sweep][NFR-026-03]")
{
    std::mt19937 random(20260926); // NOLINT(bugprone-random-generator-seed): repeatable
    const auto pick = [&](int count) {
        return static_cast<int>(random() % static_cast<unsigned>(count));
    };
    for (int round = 0; round < 6; ++round) {
        CAPTURE(round);
        std::array<std::vector<double>, 3> cuts;
        for (auto& c : cuts) {
            c.push_back(-3.0);
            for (int k = 0; k < 2 + pick(2); ++k) {
                c.push_back(c.back() + 0.5 + (0.1 * pick(10)));
            }
        }
        std::vector<SweepItem> items;
        double volume = 0.0;
        for (std::size_t x = 0; x + 1 < cuts[0].size(); ++x) {
            for (std::size_t y = 0; y + 1 < cuts[1].size(); ++y) {
                for (std::size_t z = 0; z + 1 < cuts[2].size(); ++z) {
                    if (pick(5) == 0) {
                        continue; // a gap
                    }
                    const Vec3 low(cuts[0][x], cuts[1][y], cuts[2][z]);
                    const Vec3 high(cuts[0][x + 1], cuts[1][y + 1], cuts[2][z + 1]);
                    items.push_back(item(static_cast<int>(items.size()) + 1, threeWays(low, high),
                                         0.3 + (0.1 * pick(5))));
                    volume += (high - low).prod();
                }
            }
        }
        const SweepMesh mesh = meshed(items);
        CHECK(check(mesh).volume == Approx(volume).epsilon(1e-10));
    }
}

TEST_CASE("sweep mesher: the same for any number of threads, and the progress",
          "[mesher][sweep][REQ-026-12]")
{
    std::vector<SweepItem> items;
    for (int k = 0; k < 12; ++k) {
        const int level = k / 6;
        const Vec3 low(k % 3, (k / 3) % 2, level);
        items.push_back(item(k + 1, threeWays(low, low + Vec3::Ones()), 0.2 + (0.02 * k)));
    }
    const auto one = meshSweeps(items, {.tolerance = kTol, .threads = 1});
    REQUIRE(one.has_value());
    for (const int threads : {2, 7, 0}) {
        std::mutex guard;
        std::vector<double> fractionsSeen;
        std::vector<int> done;
        MeshProgress progress;
        progress.report = [&](double f) {
            const std::scoped_lock lock(guard);
            fractionsSeen.push_back(f);
        };
        progress.stage = [&](fem::mesher::MeshStage stage, int d, int total) {
            const std::scoped_lock lock(guard);
            CHECK(stage == fem::mesher::MeshStage::Solids);
            CHECK(total == 12);
            done.push_back(d);
        };
        const auto many = meshSweeps(items, {.tolerance = kTol, .threads = threads}, progress);
        REQUIRE(many.has_value());
        CHECK(sameMesh(*one, *many));
        CHECK(std::ranges::is_sorted(fractionsSeen));
        CHECK(fractionsSeen.front() == 0.0);
        CHECK(fractionsSeen.back() == 1.0);
        CHECK(std::ranges::is_sorted(done));
        CHECK(done.back() == 12);
    }
}

TEST_CASE("sweep mesher: a cancellation stops it soon", "[mesher][sweep][REQ-026-12]")
{
    const std::vector items{item(1, {box({0, 0, 0}, {1, 1, 1})}, 0.02)};
    std::stop_source source;
    MeshProgress progress;
    progress.stop = source.get_token();
    std::chrono::steady_clock::time_point asked;
    SECTION("before")
    {
        source.request_stop();
        const auto mesh = meshSweeps(items, {}, progress);
        REQUIRE_FALSE(mesh.has_value());
        CHECK(mesh.error().cancelled);
    }
    SECTION("between the layers")
    {
        progress.report = [&](double f) {
            if (f > 0.35 && !source.stop_requested()) {
                asked = std::chrono::steady_clock::now();
                source.request_stop();
            }
        };
        const auto mesh = meshSweeps(items, {}, progress);
        const auto took = std::chrono::steady_clock::now() - asked;
        REQUIRE_FALSE(mesh.has_value());
        CHECK(mesh.error().cancelled);
        CHECK(mesh.error().conflicts.empty());
        CHECK(took < std::chrono::seconds(1)); // ~100 ms in Release
    }
}

TEST_CASE("sweep mesher: nothing to sweep, and the reasons of the geometry",
          "[mesher][sweep][REQ-026-04]")
{
    const auto mesh = meshSweeps({}, {});
    REQUIRE(mesh.has_value());
    CHECK(mesh->nodes.empty());
    CHECK(mesh->firstElement == std::vector<std::int32_t>{0});
    CHECK(fem::mesher::leftOutOf(fem::geom::SweepRefusal::NotSweepable) ==
          SweepLeftOut::NotSweepable);
    CHECK(fem::mesher::leftOutOf(fem::geom::SweepRefusal::AxisCrosses) ==
          SweepLeftOut::AxisCrosses);
    CHECK(fem::mesher::leftOutOf(fem::geom::SweepRefusal::Failed) == SweepLeftOut::Failed);
}

TEST_CASE("sweep mesher: overlaps and partial contacts are refused", "[mesher][sweep][REQ-026-15]")
{
    const auto refusedAs = [](const SweepShape& second, SweepConflict::Kind kind) {
        const auto mesh = meshSweeps(
            std::vector{item(4, {box({0, 0, 0}, {2, 2, 2})}, 0.5), item(9, {second}, 0.5)},
            {.tolerance = kTol});
        REQUIRE_FALSE(mesh.has_value());
        CHECK_FALSE(mesh.error().cancelled);
        REQUIRE(mesh.error().conflicts.size() == 1);
        const SweepConflict& conflict = mesh.error().conflicts.front();
        CHECK(conflict.kind == kind);
        CHECK(conflict.first == EntityId{4});
        CHECK(conflict.second == EntityId{9});
        // The place is on both.
        CHECK((conflict.at.array() >= -1e-6).all());
        CHECK((conflict.at.array() <= 2.0 + 1e-6).all());
    };
    refusedAs(box({1, 1, 1}, {3, 3, 3}), SweepConflict::Kind::Overlap);
    refusedAs(box({0, 0, 0}, {2, 2, 2}), SweepConflict::Kind::Overlap); // the same twice
    refusedAs(box({0.5, 0.5, 0.5}, {1.5, 1.5, 1.5}), SweepConflict::Kind::Overlap);
    refusedAs(box({2, 0, 0}, {3, 1, 2}), SweepConflict::Kind::PartialContact);
    refusedAs(box({0.5, 0.5, 2}, {1.5, 1.5, 3}), SweepConflict::Kind::PartialContact);
}
