// Feature 027, T11 (design §5.4): the edge registry over analytic shells:
// two patches sharing an edge, an edge that touches part of another, a bar
// chain on an edge, closed edges and even divisions for Quad.

#include "detail/surface_edges.hpp"
#include "surface_test_shapes.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <stop_token>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using fem::geom::ShellTopology;
using fem::geom::Vec3;
using fem::mesher::detail::divideEdges;
using fem::mesher::detail::EdgeDivision;
using fem::mesher::detail::EdgeItem;
using fem::mesher::detail::EdgeRegistryInput;
using fem::mesher::detail::FaceEdgeNodes;
using fem::mesher::detail::FaceNode;

constexpr double kTol = 1e-7;

EdgeDivision divided(const std::vector<const ShellTopology*>& shells, double h, bool even = false,
                     const std::vector<Vec3>& fixed = {},
                     const std::vector<std::array<std::int32_t, 2>>& segments = {})
{
    std::vector<EdgeItem> items;
    items.reserve(shells.size());
    for (const ShellTopology* s : shells) {
        items.push_back({.shell = s, .even = even});
    }
    EdgeRegistryInput in;
    in.items = items;
    in.fixedNodes = fixed;
    in.fixedSegments = segments;
    in.size = [h](std::size_t, int, const Vec3&) { return h; };
    in.tolerance = kTol;
    auto out = divideEdges(in);
    REQUIRE(out.has_value());
    return std::move(*out);
}

std::vector<std::int32_t> ids(const FaceEdgeNodes& e)
{
    std::vector<std::int32_t> out;
    out.reserve(e.nodes.size());
    for (const FaceNode& n : e.nodes) {
        out.push_back(n.node);
    }
    return out;
}

// The nodes lie on the edge's curve at their t, in order along it.
void checkOnCurve(const ShellTopology& shell, const std::vector<FaceEdgeNodes>& edges)
{
    REQUIRE(edges.size() == shell.edges.size());
    for (std::size_t e = 0; e < edges.size(); ++e) {
        const auto& nodes = edges[e].nodes;
        REQUIRE(nodes.size() >= 2);
        CHECK(nodes.front().t == shell.edges[e].first);
        CHECK(nodes.back().t == shell.edges[e].last);
        for (std::size_t k = 0; k < nodes.size(); ++k) {
            CHECK((shell.edges[e].curve->point(nodes[k].t) - nodes[k].point).norm() < 1e-6);
            if (k > 0) {
                CHECK(nodes[k].t > nodes[k - 1].t);
            }
        }
    }
}

FaceEdgeNodes edgeAt(const EdgeDivision& d, std::size_t item, const ShellTopology& shell,
                     const Vec3& a, const Vec3& b)
{
    const FaceEdgeNodes* found = nullptr;
    for (std::size_t e = 0; e < shell.edges.size(); ++e) {
        const Vec3 p = shell.edges[e].curve->point(shell.edges[e].first);
        const Vec3 q = shell.edges[e].curve->point(shell.edges[e].last);
        if (((p - a).norm() < 1e-9 && (q - b).norm() < 1e-9) ||
            ((p - b).norm() < 1e-9 && (q - a).norm() < 1e-9)) {
            found = &d.edges[item][e];
            break;
        }
    }
    INFO("no such edge");
    REQUIRE(found != nullptr);
    return *found;
}

} // namespace

TEST_CASE("REQ-027-22: two patches sharing an edge share its division", "[mesher][surface]")
{
    const ShellTopology a = surface_test::rectangle(0, 0, 2, 1);
    const ShellTopology b = surface_test::rectangle(2, 0, 3, 1);
    const EdgeDivision d = divided({&a, &b}, 0.25);
    checkOnCurve(a, d.edges[0]);
    checkOnCurve(b, d.edges[1]);
    CHECK(d.shared == 1);
    CHECK(d.pieces == 7);
    const FaceEdgeNodes left = edgeAt(d, 0, a, Vec3(2, 0, 0), Vec3(2, 1, 0));
    const FaceEdgeNodes right = edgeAt(d, 1, b, Vec3(2, 0, 0), Vec3(2, 1, 0));
    CHECK(ids(left) == ids(right));
    CHECK(left.nodes.size() == 5); // 1 / 0.25
    CHECK(left.frozen);
    CHECK(right.frozen);
    // A border edge used by one face only may be split by the face mesh.
    const FaceEdgeNodes bottom = edgeAt(d, 0, a, Vec3(0, 0, 0), Vec3(2, 0, 0));
    CHECK(!bottom.frozen);
    CHECK(bottom.nodes.size() == 9);
    // No node twice, every node used (the vertices are shared).
    std::set<std::int32_t> all;
    for (const auto& item : d.edges) {
        for (const FaceEdgeNodes& e : item) {
            all.insert(e.nodes.begin()->node);
            for (const FaceNode& n : e.nodes) {
                all.insert(n.node);
            }
        }
    }
    CHECK(all.size() == d.nodes.size());
    CHECK(*all.begin() == 0);
}

TEST_CASE("REQ-027-22: an edge in one shell shared by two of its faces", "[mesher][surface]")
{
    const ShellTopology box = surface_test::boxSkin(1, 2, 3);
    const EdgeDivision d = divided({&box}, 0.5);
    checkOnCurve(box, d.edges[0]);
    CHECK(d.pieces == 12);
    CHECK(d.shared == 0); // one edge per pair of faces in the shell
    for (const FaceEdgeNodes& e : d.edges[0]) {
        CHECK(e.frozen);
    }
    CHECK(d.nodes.size() == 8 + (4 * (1 + 3 + 5)));
}

TEST_CASE("REQ-027-22: an edge that touches part of another cuts it", "[mesher][surface]")
{
    // b's bottom edge (0,1)-(1,1) lies on a's top edge (0,1)-(2,1).
    const ShellTopology a = surface_test::rectangle(0, 0, 2, 1);
    const ShellTopology b = surface_test::rectangle(0, 1, 1, 2);
    const EdgeDivision d = divided({&a, &b}, 0.25);
    checkOnCurve(a, d.edges[0]);
    checkOnCurve(b, d.edges[1]);
    CHECK(d.shared == 1);
    const FaceEdgeNodes top = edgeAt(d, 0, a, Vec3(0, 1, 0), Vec3(2, 1, 0));
    const FaceEdgeNodes bottom = edgeAt(d, 1, b, Vec3(0, 1, 0), Vec3(1, 1, 0));
    REQUIRE(top.nodes.size() == 9);
    const std::vector<std::int32_t> topIds = ids(top);
    const std::vector<std::int32_t> shared = ids(bottom);
    REQUIRE(shared.size() == 5);
    // a's edge runs from (2, 1) to (0, 1): its second half has b's nodes,
    // in the other direction.
    std::vector<std::int32_t> half(topIds.begin() + 4, topIds.end());
    std::ranges::reverse(half);
    CHECK(half == shared);
    CHECK(top.frozen);
    // b's vertex (1, 1) is a node of a's edge.
    CHECK((top.nodes[4].point - Vec3(1, 1, 0)).norm() < 1e-12);
}

TEST_CASE("REQ-027-23: a bar chain on an edge gives its nodes", "[mesher][surface]")
{
    const ShellTopology a = surface_test::rectangle(0, 0, 2, 1);
    // Bar nodes 0..2 along the bottom edge, linked; node 3 apart, on it.
    const std::vector<Vec3> fixed{Vec3(0.2, 0, 0), Vec3(0.7, 0, 0), Vec3(1.4, 0, 0),
                                  Vec3(1.8, 0, 0), Vec3(5, 5, 5)};
    const std::vector<std::array<std::int32_t, 2>> segments{{0, 1}, {1, 2}};
    const EdgeDivision d = divided({&a}, 0.25, false, fixed, segments);
    checkOnCurve(a, d.edges[0]);
    const FaceEdgeNodes bottom = edgeAt(d, 0, a, Vec3(0, 0, 0), Vec3(2, 0, 0));
    const std::vector<std::int32_t> list = ids(bottom);
    CHECK(bottom.frozen);
    const auto at = [&](std::int32_t node) { return std::ranges::find(list, node) - list.begin(); };
    REQUIRE(at(0) < static_cast<std::ptrdiff_t>(list.size()));
    // The linked stretches keep the bar's nodes only.
    CHECK(at(1) == at(0) + 1);
    CHECK(at(2) == at(1) + 1);
    // Node 3 is a node of the edge too, with nodes around it by the size.
    CHECK(at(3) < static_cast<std::ptrdiff_t>(list.size()));
    CHECK(at(3) > at(2) + 1);
    CHECK(std::ranges::find(list, 4) == list.end());
    // The new nodes are numbered after the fixed ones.
    for (const std::int32_t n : list) {
        CHECK((n < 4 || n >= 5));
    }
}

TEST_CASE("REQ-027-18: with Quad, every piece has an even division", "[mesher][surface]")
{
    const ShellTopology a = surface_test::rectangle(0, 0, 1.1, 0.7);
    const ShellTopology c = surface_test::cylinder(1.0, 1.3);
    for (const double h : {0.3, 0.37, 0.5}) {
        const EdgeDivision d = divided({&a, &c}, h, true);
        for (const auto& item : d.edges) {
            for (const FaceEdgeNodes& e : item) {
                CHECK((e.nodes.size() - 1) % 2 == 0);
            }
        }
    }
}

TEST_CASE("REQ-027-16, 17: closed edges and the curvature of the curves", "[mesher][surface]")
{
    const ShellTopology c = surface_test::cylinder(1.0, 0.5);
    const EdgeDivision d = divided({&c}, 10.0); // the size does not limit
    checkOnCurve(c, d.edges[0]);
    // A circle: R pi / 8 at most, its vertex at both ends.
    const FaceEdgeNodes& bottom = d.edges[0][0];
    CHECK(bottom.nodes.front().node == bottom.nodes.back().node);
    CHECK(bottom.nodes.size() - 1 >= 16);
    // The seam: straight, one piece; its ends are the circles' vertices.
    const FaceEdgeNodes& seam = d.edges[0][2];
    CHECK(seam.nodes.size() == 2);
    CHECK(seam.nodes.front().node == bottom.nodes.front().node);
    CHECK(seam.nodes.back().node == d.edges[0][1].nodes.front().node);
}

TEST_CASE("REQ-027-21: the registry stops when asked", "[mesher][surface]")
{
    const ShellTopology a = surface_test::rectangle(0, 0, 2, 1);
    const std::vector<EdgeItem> items{{.shell = &a}};
    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source source;
    source.request_stop();
    EdgeRegistryInput in;
    in.items = items;
    in.tolerance = kTol;
    in.stop = source.get_token();
    CHECK(!divideEdges(in).has_value());
}

// NOLINTEND(bugprone-unchecked-optional-access)
