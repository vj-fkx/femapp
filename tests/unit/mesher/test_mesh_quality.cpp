#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/mesher/mesh_quality.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <stop_token>
#include <utility>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using Catch::Approx;
using fem::core::ElementFamily;
using fem::core::ElementType;
using fem::core::Mesh;
using fem::mesher::ElementQuality;
using fem::mesher::QualityLimits;
using fem::mesher::QualityMetric;
using Vec3 = Eigen::Vector3d;

constexpr double kInf = std::numeric_limits<double>::infinity();
// ElementQuality holds floats (NFR-023-03): about 7 significant digits.
constexpr double kTight = 1e-6;
constexpr double kAngle = 1e-4; // degrees

struct ElementSpec
{
    ElementType type = ElementType::Tri3;
    std::vector<int> nodes; // indices into the node list
};

Mesh meshOf(const std::vector<Vec3>& nodes, const std::vector<ElementSpec>& elements)
{
    fem::core::MeshBuilder builder;
    for (std::size_t n = 0; n < nodes.size(); ++n) {
        REQUIRE(builder.addNode(static_cast<fem::core::ExternalId>(n + 1), nodes[n]).has_value());
    }
    for (std::size_t e = 0; e < elements.size(); ++e) {
        std::vector<fem::core::ExternalId> ids;
        for (const int n : elements[e].nodes) {
            ids.push_back(n + 1);
        }
        REQUIRE(builder.addElement(elements[e].type, static_cast<fem::core::ExternalId>(e + 1), ids)
                    .has_value());
    }
    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    return std::move(*mesh);
}

// One element with all its nodes in order.
Mesh single(ElementType type, const std::vector<Vec3>& nodes)
{
    std::vector<int> all(nodes.size());
    for (std::size_t k = 0; k < all.size(); ++k) {
        all[k] = static_cast<int>(k);
    }
    return meshOf(nodes, {{.type = type, .nodes = all}});
}

ElementQuality qualityOf(ElementType type, const std::vector<Vec3>& nodes)
{
    const Mesh mesh = single(type, nodes);
    return fem::mesher::elementQuality(mesh, 0);
}

// The ideal element of each family as an affine image of Gmsh's reference
// element: equilateral triangle, square, regular tetrahedron, cube, regular
// wedge (equal edges), pyramid with equal edges.
Vec3 idealPoint(ElementFamily family, const std::array<double, 3>& xi)
{
    const double u = xi[0];
    const double v = xi[1];
    const double w = xi[2];
    const Vec3 side(0.5, std::numbers::sqrt3 / 2.0, 0.0);
    switch (family) {
    case ElementFamily::Triangle:
        return (u * Vec3::UnitX()) + (v * side);
    case ElementFamily::Quadrilateral:
        return {u, v, 0.0};
    case ElementFamily::Tetrahedron: {
        const Vec3 c0(1, 1, 1);
        const Vec3 c1(-1, 1, -1);
        const Vec3 c2(1, -1, -1);
        const Vec3 c3(-1, -1, 1);
        return c0 + (u * (c1 - c0)) + (v * (c2 - c0)) + (w * (c3 - c0));
    }
    case ElementFamily::Hexahedron:
        return {u, v, w};
    case ElementFamily::Wedge:
        return (u * Vec3::UnitX()) + (v * side) + (0.5 * (w + 1.0) * Vec3::UnitZ());
    case ElementFamily::Pyramid:
        return {u, v, std::numbers::sqrt2 * w};
    default:
        return Vec3::Zero();
    }
}

std::vector<Vec3> idealNodes(ElementType type)
{
    const auto family = fem::core::elementTypeInfo(type).family;
    std::vector<Vec3> nodes;
    for (const auto& xi : fem::core::referenceNodeCoordinates(type)) {
        nodes.push_back(idealPoint(family, xi));
    }
    return nodes;
}

struct Angles
{
    double least = 0.0;
    double most = 0.0;
};

Angles idealAngles(ElementFamily family)
{
    const double tetDihedral = std::acos(1.0 / 3.0) * 180.0 / std::numbers::pi;
    const double pyramidBase = std::atan(std::numbers::sqrt2) * 180.0 / std::numbers::pi;
    switch (family) {
    case ElementFamily::Triangle:
        return {.least = 60.0, .most = 60.0};
    case ElementFamily::Quadrilateral:
    case ElementFamily::Hexahedron:
        return {.least = 90.0, .most = 90.0};
    case ElementFamily::Tetrahedron:
        return {.least = tetDihedral, .most = tetDihedral};
    case ElementFamily::Wedge:
        return {.least = 60.0, .most = 90.0};
    case ElementFamily::Pyramid:
        return {.least = pyramidBase,
                .most = 180.0 -
                        (2.0 * std::atan(1.0 / std::numbers::sqrt2) * 180.0 / std::numbers::pi)};
    default:
        return {};
    }
}

// The 30-60-90 triangle: right angle at node 0, 30 degrees at node 1.
std::vector<Vec3> halfEquilateral()
{
    return {Vec3(0, 0, 0), Vec3(std::numbers::sqrt3, 0, 0), Vec3(0, 1, 0)};
}

bool sameBits(const ElementQuality& a, const ElementQuality& b)
{
    // Bitwise, member by member: NaN equals NaN, and one thread count gives
    // the same bits.
    const auto bits = [](float v) { return std::bit_cast<std::uint32_t>(v); };
    return bits(a.scaledJacobian) == bits(b.scaledJacobian) &&
           bits(a.aspectRatio) == bits(b.aspectRatio) && bits(a.minAngle) == bits(b.minAngle) &&
           bits(a.maxAngle) == bits(b.maxAngle);
}

std::vector<Vec3> rotated(const std::vector<Vec3>& nodes, const Eigen::Matrix3d& rotation,
                          const Vec3& shift, double scale)
{
    std::vector<Vec3> out;
    out.reserve(nodes.size());
    for (const Vec3& p : nodes) {
        out.emplace_back((scale * (rotation * p)) + shift);
    }
    return out;
}

void checkSame(const ElementQuality& a, const ElementQuality& b, double tolerance)
{
    CHECK(a.scaledJacobian == Approx(b.scaledJacobian).margin(tolerance));
    CHECK(a.aspectRatio == Approx(b.aspectRatio).epsilon(tolerance));
    CHECK(a.minAngle == Approx(b.minAngle).margin(1e3 * tolerance));
    CHECK(a.maxAngle == Approx(b.maxAngle).margin(1e3 * tolerance));
}

// A jittered grid of nx x ny Quad4 in z = 0, more than one block of the
// computation (design §5.2).
Mesh quadGrid(int nx, int ny)
{
    std::vector<Vec3> nodes;
    for (int j = 0; j <= ny; ++j) {
        for (int i = 0; i <= nx; ++i) {
            const double jitter = 0.2 * std::sin((13.0 * i) + (7.0 * j));
            nodes.emplace_back(i + jitter, j - (0.5 * jitter), 0.0);
        }
    }
    std::vector<ElementSpec> elements;
    elements.reserve(static_cast<std::size_t>(nx) * static_cast<std::size_t>(ny));
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const int a = (j * (nx + 1)) + i;
            elements.push_back(
                {.type = ElementType::Quad4, .nodes = {a, a + 1, a + nx + 2, a + nx + 1}});
        }
    }
    return meshOf(nodes, elements);
}

} // namespace

// T02 (NFR-023-03): 16 bytes per element.
TEST_CASE("an element quality takes 16 bytes", "[mesher][quality]")
{
    CHECK(sizeof(ElementQuality) == 16);
}

// T02 (REQ-023-01 to 04): the ideal element of every area and volume type,
// of any order, scores 1 and its ideal angles.
TEST_CASE("the ideal element of every type", "[mesher][quality]")
{
    for (const ElementType type : fem::core::allElementTypes()) {
        const auto& info = fem::core::elementTypeInfo(type);
        if (info.dimension < 2) {
            continue;
        }
        INFO(info.name);
        const ElementQuality q = qualityOf(type, idealNodes(type));
        CHECK(q.scaledJacobian == Approx(1.0).margin(kTight));
        CHECK(q.aspectRatio == Approx(1.0).margin(kTight));
        const Angles ideal = idealAngles(info.family);
        CHECK(q.minAngle == Approx(ideal.least).margin(kAngle));
        CHECK(q.maxAngle == Approx(ideal.most).margin(kAngle));
    }
}

// T02 (REQ-023-01): points and lines have no quality.
TEST_CASE("points and lines have no quality", "[mesher][quality]")
{
    const Mesh mesh =
        meshOf({Vec3(0, 0, 0), Vec3(1, 0, 0)}, {{.type = ElementType::Line2, .nodes = {0, 1}},
                                                {.type = ElementType::Point1, .nodes = {0}}});
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const ElementQuality q = fem::mesher::elementQuality(mesh, e);
        CHECK(std::isnan(q.scaledJacobian));
        CHECK(std::isnan(q.aspectRatio));
        CHECK(std::isnan(q.minAngle));
        CHECK(std::isnan(q.maxAngle));
        CHECK_FALSE(fem::mesher::isInverted(q));
        CHECK_FALSE(fem::mesher::isPoor(q, 1, QualityMetric::MinAngle, QualityLimits{}));
    }
}

// T02 (REQ-023-02 to 04): values worked out by hand.
TEST_CASE("quality values worked out by hand", "[mesher][quality]")
{
    SECTION("the 30-60-90 triangle")
    {
        const ElementQuality q = qualityOf(ElementType::Tri3, halfEquilateral());
        // sin 30 x 2/sqrt 3; abc / (8 (s-a)(s-b)(s-c)) = (1 + sqrt 3) / 2.
        CHECK(q.scaledJacobian == Approx(1.0 / std::sqrt(3.0)).margin(kTight));
        CHECK(q.aspectRatio == Approx((1.0 + std::sqrt(3.0)) / 2.0).margin(kTight));
        CHECK(q.minAngle == Approx(30.0).margin(kAngle));
        CHECK(q.maxAngle == Approx(90.0).margin(kAngle));
    }
    SECTION("a rhombus of 60 degrees")
    {
        const double h = std::numbers::sqrt3 / 2.0;
        const ElementQuality q = qualityOf(
            ElementType::Quad4, {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1.5, h, 0), Vec3(0.5, h, 0)});
        CHECK(q.scaledJacobian == Approx(h).margin(kTight));
        CHECK(q.aspectRatio == Approx(1.0).margin(kTight));
        CHECK(q.minAngle == Approx(60.0).margin(kAngle));
        CHECK(q.maxAngle == Approx(120.0).margin(kAngle));
    }
    SECTION("a rectangle 2 x 1")
    {
        const ElementQuality q = qualityOf(
            ElementType::Quad4, {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 1, 0), Vec3(0, 1, 0)});
        CHECK(q.scaledJacobian == Approx(1.0).margin(kTight));
        CHECK(q.aspectRatio == Approx(2.0).margin(kTight));
        CHECK(q.minAngle == Approx(90.0).margin(kAngle));
        CHECK(q.maxAngle == Approx(90.0).margin(kAngle));
    }
    SECTION("a trapezoid")
    {
        const ElementQuality q = qualityOf(
            ElementType::Quad4, {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(3, 1, 0), Vec3(1, 1, 0)});
        // Axes (6, 0) and (0, 2); corners of 45 and 135 degrees.
        CHECK(q.scaledJacobian == Approx(std::sqrt(0.5)).margin(kTight));
        CHECK(q.aspectRatio == Approx(3.0).margin(kTight));
        CHECK(q.minAngle == Approx(45.0).margin(kAngle));
        CHECK(q.maxAngle == Approx(135.0).margin(kAngle));
    }
    SECTION("a concave quadrilateral has a reflex corner")
    {
        const ElementQuality q = qualityOf(
            ElementType::Quad4, {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(0.5, 0.5, 0), Vec3(0, 2, 0)});
        CHECK(q.maxAngle > 180.0F);
        CHECK(q.scaledJacobian < 0.0F);
    }
    SECTION("a flattened tetrahedron")
    {
        const ElementQuality q = qualityOf(
            ElementType::Tet4, {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 0.1)});
        // The corners at nodes 1 and 2: 0.1 / (sqrt 2 sqrt 1.01) x sqrt 2.
        CHECK(q.scaledJacobian == Approx(0.1 / std::sqrt(1.01)).margin(kTight));
        // The least dihedral, at edge 1-2: atan(sqrt 0.02).
        CHECK(q.minAngle ==
              Approx(std::atan(std::sqrt(0.02)) * 180.0 / std::numbers::pi).margin(kAngle));
        CHECK(q.maxAngle == Approx(90.0).margin(kAngle));
        CHECK(q.aspectRatio > 3.0F);
    }
    SECTION("a twisted hexahedron")
    {
        std::vector<Vec3> nodes = idealNodes(ElementType::Hex8);
        const Eigen::Matrix3d twist =
            Eigen::AngleAxisd(std::numbers::pi / 6.0, Vec3::UnitZ()).toRotationMatrix();
        for (std::size_t k = 4; k < 8; ++k) {
            nodes[k] = twist * nodes[k];
        }
        const ElementQuality q = qualityOf(ElementType::Hex8, nodes);
        CHECK(q.scaledJacobian > 0.0F);
        CHECK(q.scaledJacobian < 0.95F);
    }
    SECTION("a Quad8 with a curved edge is worse than its corners")
    {
        std::vector<Vec3> nodes = idealNodes(ElementType::Quad8);
        const ElementQuality straight = qualityOf(ElementType::Quad8, nodes);
        CHECK(straight.scaledJacobian == Approx(1.0).margin(kTight));
        nodes[4] = Vec3(0.0, -0.5, 0.0); // the middle of edge 0-1, pushed in
        const ElementQuality curved = qualityOf(ElementType::Quad8, nodes);
        CHECK(curved.scaledJacobian < 0.99F);
        CHECK(curved.scaledJacobian > 0.0F);
        // Aspect ratio and angles are measured by the corners.
        CHECK(curved.aspectRatio == Approx(1.0).margin(kTight));
        CHECK(curved.minAngle == Approx(90.0).margin(kAngle));
    }
}

// T02 (REQ-023-02, 03, 07): inverted and degenerate elements.
TEST_CASE("inverted and degenerate elements", "[mesher][quality]")
{
    const QualityLimits limits;
    SECTION("a clockwise triangle in the XY plane is inverted")
    {
        const ElementQuality q =
            qualityOf(ElementType::Tri3,
                      {Vec3(0, 0, 0), Vec3(0.5, std::numbers::sqrt3 / 2.0, 0), Vec3(1, 0, 0)});
        CHECK(q.scaledJacobian == Approx(-1.0).margin(kTight));
        CHECK(q.aspectRatio == Approx(1.0).margin(kTight));
        CHECK(q.minAngle == Approx(60.0).margin(kAngle)); // still geometric
        CHECK(fem::mesher::isInverted(q));
        // REQ-023-07: inverted is poor in every metric.
        CHECK(fem::mesher::isPoor(q, 2, QualityMetric::AspectRatio, limits));
        CHECK(fem::mesher::isPoor(q, 2, QualityMetric::MinAngle, limits));
    }
    SECTION("a triangle with collinear corners")
    {
        const ElementQuality q =
            qualityOf(ElementType::Tri3, {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(2, 0, 0)});
        CHECK(q.scaledJacobian == 0.0F);
        CHECK(std::isinf(q.aspectRatio));
        CHECK(fem::mesher::isInverted(q));
    }
    SECTION("a triangle with a repeated corner")
    {
        const ElementQuality q =
            qualityOf(ElementType::Tri3, {Vec3(0, 0, 0), Vec3(0, 0, 0), Vec3(1, 1, 0)});
        CHECK(q.scaledJacobian == 0.0F);
        CHECK(std::isinf(q.aspectRatio));
    }
    SECTION("a flat tetrahedron")
    {
        const ElementQuality q = qualityOf(
            ElementType::Tet4, {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(1, 1, 0)});
        CHECK(q.scaledJacobian == 0.0F);
        CHECK(std::isinf(q.aspectRatio));
    }
    SECTION("an inverted tetrahedron")
    {
        std::vector<Vec3> nodes = idealNodes(ElementType::Tet4);
        std::swap(nodes[1], nodes[2]);
        const ElementQuality q = qualityOf(ElementType::Tet4, nodes);
        CHECK(q.scaledJacobian == Approx(-1.0).margin(kTight));
        CHECK(q.aspectRatio == Approx(1.0).margin(kTight));
    }
    SECTION("an inverted hexahedron")
    {
        std::vector<Vec3> nodes = idealNodes(ElementType::Hex8);
        for (std::size_t k = 0; k < 4; ++k) {
            std::swap(nodes[k], nodes[k + 4]);
        }
        const ElementQuality q = qualityOf(ElementType::Hex8, nodes);
        CHECK(q.scaledJacobian == Approx(-1.0).margin(kTight));
    }
    SECTION("a sliver triangle is poor in aspect ratio")
    {
        const ElementQuality q =
            qualityOf(ElementType::Tri3, {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0.5, 0.05, 0)});
        CHECK(q.aspectRatio > 5.0F);
        CHECK(fem::mesher::isPoor(q, 2, QualityMetric::AspectRatio, limits));
        CHECK(fem::mesher::isPoor(q, 2, QualityMetric::MinAngle, limits));
        CHECK_FALSE(fem::mesher::isInverted(q));
    }
}

// T02 (REQ-023-01): the metrics do not change with translation, rotation
// and scale.
TEST_CASE("quality is invariant under moves and scale", "[mesher][quality]")
{
    const Eigen::Matrix3d any =
        Eigen::AngleAxisd(0.7, Vec3(1, 2, 3).normalized()).toRotationMatrix();
    const Eigen::Matrix3d aboutZ = Eigen::AngleAxisd(1.1, Vec3::UnitZ()).toRotationMatrix();
    struct Case
    {
        ElementType type;
        std::vector<Vec3> nodes;
        bool planar; // area elements keep the XY plane, to keep their sign
    };
    std::vector<Vec3> skewHex = idealNodes(ElementType::Hex8);
    skewHex[6] += Vec3(0.3, 0.2, 0.4);
    std::vector<Vec3> tet10 = idealNodes(ElementType::Tet10);
    tet10[5] += Vec3(0.1, 0.0, 0.1);
    const std::vector<Case> cases = {
        {.type = ElementType::Tri3, .nodes = halfEquilateral(), .planar = true},
        {.type = ElementType::Quad4,
         .nodes = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(3, 1, 0), Vec3(1, 1, 0)},
         .planar = true},
        {.type = ElementType::Tet4,
         .nodes = {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0.2, 1, 0), Vec3(0.3, 0.1, 0.5)},
         .planar = false},
        {.type = ElementType::Hex8, .nodes = skewHex, .planar = false},
        {.type = ElementType::Tet10, .nodes = tet10, .planar = false},
    };
    for (const Case& c : cases) {
        INFO(fem::core::elementTypeInfo(c.type).name);
        const ElementQuality base = qualityOf(c.type, c.nodes);
        const Eigen::Matrix3d& rotation = c.planar ? aboutZ : any;
        checkSame(base, qualityOf(c.type, rotated(c.nodes, rotation, Vec3(1e6, -2e6, 0), 1.0)),
                  1e-5);
        checkSame(base, qualityOf(c.type, rotated(c.nodes, rotation, Vec3(0, 0, 0), 1e-3)), 1e-5);
        checkSame(base, qualityOf(c.type, rotated(c.nodes, rotation, Vec3(5, 5, 0), 1e3)), 1e-5);
    }
}

// T02 (REQ-023-02): area elements off the XY plane use their own normal.
TEST_CASE("area elements off the XY plane", "[mesher][quality]")
{
    const double h = std::numbers::sqrt3 / 2.0;
    const ElementQuality forward =
        qualityOf(ElementType::Tri3, {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0.5, 0, h)});
    const ElementQuality backward =
        qualityOf(ElementType::Tri3, {Vec3(0, 0, 0), Vec3(0.5, 0, h), Vec3(1, 0, 0)});
    CHECK(forward.scaledJacobian == Approx(1.0).margin(kTight));
    CHECK(backward.scaledJacobian == Approx(1.0).margin(kTight)); // no orientation in 3D
    CHECK(forward.minAngle == Approx(60.0).margin(kAngle));
    // A surface in 3D: a skewed quad in a tilted plane.
    const Eigen::Matrix3d tilt = Eigen::AngleAxisd(0.4, Vec3::UnitX()).toRotationMatrix();
    const std::vector<Vec3> trapezoid = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(3, 1, 0),
                                         Vec3(1, 1, 0)};
    const ElementQuality tilted =
        qualityOf(ElementType::Quad4, rotated(trapezoid, tilt, Vec3(0, 0, 1), 1.0));
    CHECK(tilted.scaledJacobian == Approx(std::sqrt(0.5)).margin(kTight));
    CHECK(tilted.aspectRatio == Approx(3.0).margin(kTight));
}

// T02 (REQ-023-05): the same with any number of threads; progress grows to
// 1; cancellation gives nothing.
TEST_CASE("quality on several threads and its cancellation", "[mesher][quality]")
{
    const Mesh mesh = quadGrid(220, 100); // 22 000 elements, two blocks
    std::vector<double> steps;
    fem::mesher::MeshProgress progress;
    progress.report = [&](double f) { steps.push_back(f); };
    const auto one = fem::mesher::computeQuality(mesh, progress, 1);
    REQUIRE(one.has_value());
    REQUIRE(one->elements.size() == static_cast<std::size_t>(mesh.elementCount()));
    REQUIRE_FALSE(steps.empty());
    CHECK(std::ranges::is_sorted(steps));
    CHECK(steps.back() == 1.0);
    for (const int threads : {2, 8, 0}) {
        const auto other = fem::mesher::computeQuality(mesh, {}, threads);
        REQUIRE(other.has_value());
        REQUIRE(other->elements.size() == one->elements.size());
        bool same = true;
        for (std::size_t e = 0; e < one->elements.size(); ++e) {
            same = same && sameBits(other->elements[e], one->elements[e]);
        }
        CHECK(same);
    }
    for (int e = 0; e < mesh.elementCount(); e += 997) {
        const ElementQuality q = fem::mesher::elementQuality(mesh, e);
        CHECK(sameBits(q, one->elements[static_cast<std::size_t>(e)]));
    }

    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source source;
    source.request_stop();
    progress.stop = source.get_token();
    CHECK_FALSE(fem::mesher::computeQuality(mesh, progress, 4).has_value());

    const Mesh empty = meshOf({Vec3(0, 0, 0)}, {{.type = ElementType::Point1, .nodes = {0}}});
    const auto none = fem::mesher::computeQuality(empty);
    REQUIRE(none.has_value());
    CHECK(none->elements.size() == 1);
}

// T02 (REQ-023-07): the limits.
TEST_CASE("quality limits by metric and dimension", "[mesher][quality]")
{
    QualityLimits limits;
    CHECK(fem::mesher::limitOf(limits, QualityMetric::ScaledJacobian, 2) == 0.3);
    CHECK(fem::mesher::limitOf(limits, QualityMetric::AspectRatio, 3) == 5.0);
    CHECK(fem::mesher::limitOf(limits, QualityMetric::MinAngle, 2) == 20.0);
    CHECK(fem::mesher::limitOf(limits, QualityMetric::MaxAngle, 2) == 150.0);
    CHECK(fem::mesher::limitOf(limits, QualityMetric::MinAngle, 3) == 10.0);
    CHECK(fem::mesher::limitOf(limits, QualityMetric::MaxAngle, 3) == 165.0);
    fem::mesher::setLimit(limits, QualityMetric::MinAngle, 3, 12.0);
    fem::mesher::setLimit(limits, QualityMetric::AspectRatio, 2, 4.0);
    CHECK(limits.minAngle3d == 12.0);
    CHECK(limits.minAngle2d == 20.0);
    CHECK(limits.aspectRatio == 4.0);
    CHECK(fem::mesher::lowerIsWorse(QualityMetric::ScaledJacobian));
    CHECK(fem::mesher::lowerIsWorse(QualityMetric::MinAngle));
    CHECK_FALSE(fem::mesher::lowerIsWorse(QualityMetric::AspectRatio));
    CHECK_FALSE(fem::mesher::lowerIsWorse(QualityMetric::MaxAngle));

    // A flattened tetrahedron: a least dihedral of 8 degrees is poor in 3D,
    // under the 3D limit; the same value would be poor in 2D too.
    const ElementQuality flat = qualityOf(
        ElementType::Tet4, {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 0.1)});
    CHECK(fem::mesher::isPoor(flat, 3, QualityMetric::MinAngle, QualityLimits{}));
    ElementQuality fifteen = flat;
    fifteen.minAngle = 15.0F;
    CHECK_FALSE(fem::mesher::isPoor(fifteen, 3, QualityMetric::MinAngle, QualityLimits{}));
    CHECK(fem::mesher::isPoor(fifteen, 2, QualityMetric::MinAngle, QualityLimits{}));
}

// T02 (REQ-023-13, 17): statistics over the area and volume elements.
TEST_CASE("quality statistics", "[mesher][quality]")
{
    const double h = std::numbers::sqrt3 / 2.0;
    const std::vector<Vec3> nodes = {Vec3(0, 0, 0),
                                     Vec3(1, 0, 0),
                                     Vec3(0.5, h, 0),
                                     Vec3(10, 0, 0),
                                     Vec3(10 + std::numbers::sqrt3, 0, 0),
                                     Vec3(10, 1, 0),
                                     Vec3(20, 0, 0),
                                     Vec3(20.5, h, 0),
                                     Vec3(21, 0, 0)};
    const Mesh mesh = meshOf(nodes, {{.type = ElementType::Line2, .nodes = {0, 1}},
                                     {.type = ElementType::Tri3, .nodes = {0, 1, 2}},
                                     {.type = ElementType::Tri3, .nodes = {3, 4, 5}},
                                     {.type = ElementType::Tri3, .nodes = {6, 7, 8}}});
    const auto quality = fem::mesher::computeQuality(mesh);
    REQUIRE(quality.has_value());
    const auto indexOf = [&](fem::core::ExternalId id) { return mesh.findElement(id).value(); };
    const QualityLimits limits;

    const auto angles = fem::mesher::qualityStats(mesh, *quality, QualityMetric::MinAngle, limits);
    CHECK(angles.measured == 3);
    CHECK(angles.area == 3);
    CHECK(angles.volume == 0);
    CHECK(angles.min == Approx(30.0).margin(kAngle));
    CHECK(angles.max == Approx(60.0).margin(kAngle));
    CHECK(angles.mean == Approx(50.0).margin(kAngle));
    CHECK(angles.worst == indexOf(3));
    CHECK(angles.worstValue == Approx(30.0).margin(kAngle));
    CHECK(angles.poor == 1); // the inverted one
    CHECK(angles.inverted == 1);
    CHECK(angles.firstInverted == indexOf(4));

    const auto jacobian =
        fem::mesher::qualityStats(mesh, *quality, QualityMetric::ScaledJacobian, limits);
    CHECK(jacobian.worst == indexOf(4));
    CHECK(jacobian.min == Approx(-1.0).margin(kTight));
    CHECK(jacobian.max == Approx(1.0).margin(kTight));

    const auto aspect =
        fem::mesher::qualityStats(mesh, *quality, QualityMetric::AspectRatio, limits);
    CHECK(aspect.worst == indexOf(3));
    CHECK(aspect.worstValue == Approx((1.0 + std::sqrt(3.0)) / 2.0).margin(kTight));

    // A degenerate element: +inf is the worst, left out of min, mean and max.
    const Mesh withDegenerate =
        meshOf({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(2, 0, 0), Vec3(0.5, h, 0)},
               {{.type = ElementType::Tri3, .nodes = {0, 1, 3}},
                {.type = ElementType::Tri3, .nodes = {0, 1, 2}}});
    const auto degenerate = fem::mesher::computeQuality(withDegenerate);
    REQUIRE(degenerate.has_value());
    const auto stats =
        fem::mesher::qualityStats(withDegenerate, *degenerate, QualityMetric::AspectRatio, limits);
    CHECK(std::isinf(stats.worstValue));
    CHECK(stats.worst == withDegenerate.findElement(2).value());
    CHECK(stats.max == Approx(1.0).margin(kTight));
    CHECK(stats.mean == Approx(1.0).margin(kTight));

    // No area or volume elements.
    const Mesh bars =
        meshOf({Vec3(0, 0, 0), Vec3(1, 0, 0)}, {{.type = ElementType::Line2, .nodes = {0, 1}}});
    const auto barQuality = fem::mesher::computeQuality(bars);
    REQUIRE(barQuality.has_value());
    const auto none = fem::mesher::qualityStats(bars, *barQuality, QualityMetric::MinAngle, limits);
    CHECK(none.measured == 0);
    CHECK(none.worst == -1);
    CHECK(none.min == 0.0);
    CHECK(none.mean == 0.0);
    CHECK(none.max == 0.0);
}

// T02 (REQ-023-13): the bins of the histogram.
TEST_CASE("quality histogram bins", "[mesher][quality]")
{
    using fem::mesher::binOf;
    CHECK(binOf(0.0, 0.0, 1.0, 4) == 0);
    CHECK(binOf(0.25, 0.0, 1.0, 4) == 1);
    CHECK(binOf(0.49, 0.0, 1.0, 4) == 1);
    CHECK(binOf(1.0, 0.0, 1.0, 4) == 3);
    CHECK(binOf(2.0, 0.0, 1.0, 4) == 3);
    CHECK(binOf(-1.0, 0.0, 1.0, 4) == 0);
    CHECK(binOf(kInf, 0.0, 1.0, 4) == 3);
    CHECK(binOf(-kInf, 0.0, 1.0, 4) == 0);
    CHECK(binOf(std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0, 4) == -1);
    CHECK(binOf(0.5, 0.0, 1.0, 0) == 0);
    CHECK(binOf(0.5, 1.0, 1.0, 4) == 0);

    const double h = std::numbers::sqrt3 / 2.0;
    const Mesh mesh = meshOf({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0.5, h, 0), Vec3(10, 0, 0),
                              Vec3(10 + std::numbers::sqrt3, 0, 0), Vec3(10, 1, 0)},
                             {{.type = ElementType::Line2, .nodes = {0, 1}},
                              {.type = ElementType::Tri3, .nodes = {0, 1, 2}},
                              {.type = ElementType::Tri3, .nodes = {3, 4, 5}},
                              {.type = ElementType::Tri3, .nodes = {0, 1, 2}}});
    const auto quality = fem::mesher::computeQuality(mesh);
    REQUIRE(quality.has_value());
    const auto histogram =
        fem::mesher::qualityHistogram(*quality, QualityMetric::MinAngle, 0.0, 90.0, 4);
    CHECK(histogram.lower == 0.0);
    CHECK(histogram.upper == 90.0);
    CHECK(histogram.counts == std::vector<int>{0, 1, 2, 0}); // the line left out
    CHECK(fem::mesher::qualityHistogram(*quality, QualityMetric::MinAngle, 0.0, 90.0, 0)
              .counts.empty());
    const auto flat =
        fem::mesher::qualityHistogram(*quality, QualityMetric::MinAngle, 60.0, 60.0, 5);
    CHECK(flat.counts == std::vector<int>{3, 0, 0, 0, 0});
}

// T02 (REQ-023-06): the least angle of a free region in the 022 report is
// that of the MinAngle metric over its elements.
TEST_CASE("the least angle of a free region is the metric's", "[mesher][quality]")
{
    using fem::geom::LineEntity;
    using fem::geom::RegionEdge;
    using fem::geom::RegionEntity;
    for (const auto element : {fem::geom::RegionElement::Tri, fem::geom::RegionElement::Quad}) {
        fem::geom::Drawing drawing;
        RegionEntity region;
        fem::geom::RegionLoop loop;
        const std::vector<fem::geom::Vec3> points = {
            fem::geom::Vec3(0, 0, 0), fem::geom::Vec3(4, 0, 0), fem::geom::Vec3(5, 2, 0),
            fem::geom::Vec3(0, 3, 0)};
        for (std::size_t k = 0; k < points.size(); ++k) {
            loop.push_back(RegionEdge{
                .shape = LineEntity{.start = points[k], .end = points[(k + 1) % points.size()]},
                .reversed = false});
        }
        region.loops.push_back(std::move(loop));
        region.mesh.element = element;
        region.mesh.method = fem::geom::RegionMethod::Free;
        fem::geom::DrawingEdit edit;
        edit.added.push_back(fem::geom::Entity{.id = drawing.nextId(), .shape = std::move(region)});
        drawing.apply(edit);

        fem::mesher::DrawingMeshOptions options;
        options.lines.defaults.length = 0.4;
        const auto result = fem::mesher::meshDrawing(drawing, options);
        REQUIRE(result.has_value());
        REQUIRE(result->report.regions.meshed.size() == 1);
        const auto quality = fem::mesher::computeQuality(result->mesh);
        REQUIRE(quality.has_value());
        const auto stats = fem::mesher::qualityStats(result->mesh, *quality,
                                                     QualityMetric::MinAngle, QualityLimits{});
        CHECK(result->report.regions.meshed[0].minAngle == Approx(stats.min).margin(kAngle));
    }
}

// NOLINTEND(bugprone-unchecked-optional-access)
