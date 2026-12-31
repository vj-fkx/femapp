// REQ-029-12: the Pyramid14 element (design 029 §5.6): the Pyramid13
// functions minus c_i b plus the base bubble b at the centre node, and the
// 3D elasticity element on it. The patch tests on meshes (alone and with
// Hex27 and Tet10) are in test_quadratic_continuum.cpp, next to the other
// quadratic types.

#include "detail/model_validation.hpp"
#include "detail/quadratic_continuum.hpp"

#include <fem/core/element_integration.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/quadrature.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/core/solid.hpp>
#include <fem/core/solid_element.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <random>
#include <vector>

using fem::core::ElementFamily;
using fem::core::ElementNodes;
using fem::core::ElementType;
using fem::core::Integration;
using fem::core::ShapeValues;
using fem::core::SolidData;
using fem::core::SolidTensor;
namespace qc = fem::core::detail;

namespace {

using Point = std::array<double, 3>;
using Field = std::function<double(const Point&)>;

constexpr int kPoints = 100;
constexpr std::size_t kNodes = 14;

Point randomPoint(std::mt19937& random, double bottom = 0.0, double top = 1.0)
{
    std::uniform_real_distribution<double> height(bottom, top);
    std::uniform_real_distribution<double> symmetric(-1.0, 1.0);
    const double z = height(random);
    const double r = 1.0 - z;
    return {r * symmetric(random), r * symmetric(random), z};
}

ShapeValues shape(ElementType type, const Point& xi)
{
    ShapeValues values;
    fem::core::evaluateShape(type, xi, values);
    return values;
}

ShapeValues pyramid14(const Point& xi)
{
    return shape(ElementType::Pyramid14, xi);
}

double interpolate(const ShapeValues& values, const Field& f)
{
    const auto nodes = fem::core::referenceNodeCoordinates(ElementType::Pyramid14);
    double sum = 0.0;
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        sum += values.n.at(i) * f(nodes[i]);
    }
    return sum;
}

bool finite(const ShapeValues& values)
{
    for (int i = 0; i < values.count; ++i) {
        const auto ii = static_cast<std::size_t>(i);
        if (!std::isfinite(values.n.at(ii))) {
            return false;
        }
        for (const double d : values.dn.at(ii)) {
            if (!std::isfinite(d)) {
                return false;
            }
        }
    }
    return true;
}

// Linear and quadratic fields: the Pyramid13 space, which Pyramid14 keeps.
const std::vector<Field> kComplete = {
    [](const Point&) { return 1.0; },           [](const Point& p) { return p[0]; },
    [](const Point& p) { return p[1]; },        [](const Point& p) { return p[2]; },
    [](const Point& p) { return p[0] * p[0]; }, [](const Point& p) { return p[1] * p[1]; },
    [](const Point& p) { return p[2] * p[2]; }, [](const Point& p) { return p[0] * p[1]; },
    [](const Point& p) { return p[1] * p[2]; }, [](const Point& p) { return p[0] * p[2]; },
};

// Tri6 order of each triangular face (corners a, b, apex; edges a-b,
// b-apex, apex-a) and the Quad9 order of the base.
constexpr std::array<std::array<std::size_t, 6>, 4> kTriangles = {{
    {0, 1, 4, 5, 9, 7},
    {1, 2, 4, 8, 11, 9},
    {2, 3, 4, 10, 12, 11},
    {3, 0, 4, 6, 7, 12},
}};
constexpr std::array<std::size_t, 9> kBase = {0, 1, 2, 3, 5, 8, 10, 6, 13};

constexpr double kE = 210000.0;
constexpr double kNu = 0.3;

SolidData solidData()
{
    SolidData data;
    data.youngsModulus = kE;
    data.poissonsRatio = kNu;
    return data;
}

const Eigen::Matrix3d& affineMap()
{
    static const Eigen::Matrix3d map = [] {
        Eigen::Matrix3d m;
        m << 1.1, 0.2, 0.05, -0.1, 0.9, 0.1, 0.05, -0.15, 1.2;
        return m;
    }();
    return map;
}

// The reference Pyramid14 under an affine map; with `curve`, the mid and
// centre nodes moved by up to that much (deterministic).
ElementNodes element(double curve = 0.0)
{
    const auto reference = fem::core::referenceNodeCoordinates(ElementType::Pyramid14);
    ElementNodes nodes;
    nodes.type = ElementType::Pyramid14;
    nodes.count = static_cast<int>(reference.size());
    std::mt19937 random(23);
    std::uniform_real_distribution<double> symmetric(-1.0, 1.0);
    for (std::size_t i = 0; i < reference.size(); ++i) {
        const Eigen::Vector3d r(reference[i][0], reference[i][1], reference[i][2]);
        nodes.x[i] = affineMap() * r + Eigen::Vector3d(2.0, 1.0, 0.5);
        if (i >= 5) {
            nodes.x[i] +=
                curve * Eigen::Vector3d(symmetric(random), symmetric(random), symmetric(random));
        }
    }
    return nodes;
}

struct Computed
{
    Eigen::MatrixXd k;
    Eigen::VectorXd f;
};

Computed compute(const ElementNodes& nodes, const SolidData& data)
{
    constexpr Eigen::Index kDofs = 3 * kNodes;
    Computed c{.k = Eigen::MatrixXd::Zero(kDofs, kDofs), .f = Eigen::VectorXd::Zero(kDofs)};
    const auto ok = qc::quadraticSolidStiffness(nodes, data, Integration::Full, c.k, c.f);
    INFO((ok ? std::string() : ok.error().message));
    REQUIRE(ok);
    return c;
}

} // namespace

TEST_CASE("REQ-029-12: Pyramid14 is a Lagrange basis, finite at the apex", "[core][shape]")
{
    REQUIRE(fem::core::hasShapeFunctions(ElementType::Pyramid14));
    const auto nodes = fem::core::referenceNodeCoordinates(ElementType::Pyramid14);
    REQUIRE(nodes.size() == kNodes);
    for (std::size_t j = 0; j < nodes.size(); ++j) {
        const ShapeValues values = pyramid14(nodes[j]);
        REQUIRE(values.count == static_cast<int>(kNodes));
        REQUIRE(finite(values));
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            INFO("node " << j << ", function " << i);
            CHECK(std::abs(values.n.at(i) - (i == j ? 1.0 : 0.0)) < 1e-14);
        }
    }

    std::mt19937 random(5);
    std::vector<Point> points;
    for (int p = 0; p < kPoints; ++p) {
        points.push_back(randomPoint(random));
        points.push_back(randomPoint(random, 0.999, 1.0 - 1e-13));
    }
    points.push_back({0.0, 0.0, 1.0});
    for (const Point& xi : points) {
        INFO("at " << xi[0] << ", " << xi[1] << ", " << xi[2]);
        const ShapeValues values = pyramid14(xi);
        REQUIRE(finite(values));
        double sum = 0.0;
        Point gradient{};
        for (std::size_t i = 0; i < kNodes; ++i) {
            sum += values.n.at(i);
            for (std::size_t k = 0; k < 3; ++k) {
                gradient.at(k) += values.dn.at(i).at(k);
            }
        }
        CHECK(std::abs(sum - 1.0) < 1e-13);
        for (const double g : gradient) {
            CHECK(std::abs(g) < 1e-12);
        }
    }

    // At the apex the bubble and its gradient vanish: the other functions
    // are those of the Pyramid13 there.
    const ShapeValues apex = pyramid14({0.0, 0.0, 1.0});
    const ShapeValues apex13 = shape(ElementType::Pyramid13, {0.0, 0.0, 1.0});
    for (std::size_t k = 0; k < 3; ++k) {
        CHECK(apex.dn.at(13).at(k) == 0.0);
    }
    for (std::size_t i = 0; i < 13; ++i) {
        for (std::size_t k = 0; k < 3; ++k) {
            CHECK(std::abs(apex.dn.at(i).at(k) - apex13.dn.at(i).at(k)) < 1e-14);
        }
    }
}

TEST_CASE("REQ-029-12: Pyramid14 reproduces linear and quadratic fields", "[core][shape]")
{
    const auto nodes = fem::core::referenceNodeCoordinates(ElementType::Pyramid14);
    std::mt19937 random(9);
    std::vector<Point> points;
    points.reserve(kPoints);
    for (int p = 0; p < kPoints; ++p) {
        points.push_back(randomPoint(random));
    }
    points.push_back({0.0, 0.0, 1.0});
    for (const Point& xi : points) {
        INFO("at " << xi[0] << ", " << xi[1] << ", " << xi[2]);
        const ShapeValues values = pyramid14(xi);
        for (const Field& f : kComplete) {
            CHECK(std::abs(interpolate(values, f) - f(xi)) < 1e-13);
        }
        // The Jacobian of the reference pyramid is the identity.
        for (std::size_t a = 0; a < 3; ++a) {
            for (std::size_t k = 0; k < 3; ++k) {
                double jacobian = 0.0;
                for (std::size_t i = 0; i < nodes.size(); ++i) {
                    jacobian += values.dn.at(i).at(k) * nodes[i].at(a);
                }
                CHECK(std::abs(jacobian - (a == k ? 1.0 : 0.0)) < 1e-12);
            }
        }
    }
    // On the base: the whole Quad9 space, x^2 y^2 included.
    std::uniform_real_distribution<double> symmetric(-1.0, 1.0);
    const Field biquadratic = [](const Point& p) { return p[0] * p[0] * p[1] * p[1]; };
    for (int p = 0; p < kPoints; ++p) {
        const Point xi = {symmetric(random), symmetric(random), 0.0};
        CHECK(std::abs(interpolate(pyramid14(xi), biquadratic) - biquadratic(xi)) < 1e-13);
    }
}

TEST_CASE("REQ-029-12: Pyramid14 faces match Tri6 and Quad9", "[core][shape]")
{
    const auto nodes = fem::core::referenceNodeCoordinates(ElementType::Pyramid14);
    std::mt19937 random(13);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    std::uniform_real_distribution<double> symmetric(-1.0, 1.0);

    // Triangles: the Tri6 functions of the face's nodes (as the Tet10 and
    // the Wedge18 triangles); the centre function vanishes there.
    for (std::size_t f = 0; f < kTriangles.size(); ++f) {
        const auto& face = kTriangles.at(f);
        const Point& a = nodes[face[0]];
        const Point& b = nodes[face[1]];
        const Point& c = nodes[face[2]];
        for (int p = 0; p < kPoints; ++p) {
            const double s = unit(random);
            const double t = unit(random) * (1.0 - s);
            Point x{};
            for (std::size_t k = 0; k < 3; ++k) {
                x.at(k) = a.at(k) + s * (b.at(k) - a.at(k)) + t * (c.at(k) - a.at(k));
            }
            const ShapeValues tri = shape(ElementType::Tri6, {s, t, 0.0});
            const ShapeValues values = pyramid14(x);
            std::array<double, kNodes> expected{};
            for (std::size_t k = 0; k < 6; ++k) {
                expected.at(face.at(k)) = tri.n.at(k);
            }
            for (std::size_t i = 0; i < kNodes; ++i) {
                INFO("face " << f << ", function " << i);
                CHECK(std::abs(values.n.at(i) - expected.at(i)) < 1e-13);
            }
        }
    }

    // Base: the Quad9 functions (as the Hex27 and Wedge18 quadrilaterals),
    // with their in-plane derivatives.
    for (int p = 0; p < kPoints; ++p) {
        const Point xi = {symmetric(random), symmetric(random), 0.0};
        const ShapeValues quad = shape(ElementType::Quad9, xi);
        const ShapeValues values = pyramid14(xi);
        std::array<double, kNodes> expected{};
        std::array<std::array<double, 2>, kNodes> expectedGradient{};
        for (std::size_t k = 0; k < 9; ++k) {
            expected.at(kBase.at(k)) = quad.n.at(k);
            expectedGradient.at(kBase.at(k)) = {quad.dn.at(k)[0], quad.dn.at(k)[1]};
        }
        for (std::size_t i = 0; i < kNodes; ++i) {
            INFO("base, function " << i);
            CHECK(std::abs(values.n.at(i) - expected.at(i)) < 1e-13);
            CHECK(std::abs(values.dn.at(i)[0] - expectedGradient.at(i)[0]) < 1e-12);
            CHECK(std::abs(values.dn.at(i)[1] - expectedGradient.at(i)[1]) < 1e-12);
        }
    }
}

TEST_CASE("REQ-029-12: Pyramid14 derivatives match finite differences", "[core][shape]")
{
    constexpr double kStep = 1e-7;
    std::mt19937 random(17);
    for (int p = 0; p < kPoints; ++p) {
        const Point xi =
            p % 2 == 0 ? randomPoint(random, 0.0, 0.9) : randomPoint(random, 0.9, 0.99);
        const Point inside = {0.98 * xi[0], 0.98 * xi[1], xi[2] + 1e-5};
        const ShapeValues at = pyramid14(inside);
        for (std::size_t k = 0; k < 3; ++k) {
            Point forward = inside;
            Point backward = inside;
            forward.at(k) += kStep;
            backward.at(k) -= kStep;
            const ShapeValues plus = pyramid14(forward);
            const ShapeValues minus = pyramid14(backward);
            for (std::size_t i = 0; i < kNodes; ++i) {
                const double fd = (plus.n.at(i) - minus.n.at(i)) / (2.0 * kStep);
                INFO("function " << i << ", direction " << k << ", z " << inside[2]);
                CHECK(std::abs(fd - at.dn.at(i).at(k)) < 1e-6 * (1.0 + std::abs(fd)));
            }
        }
    }
}

TEST_CASE("REQ-029-12: Pyramid14 rules, faces and accepted type", "[core][quadratic]")
{
    CHECK(fem::core::integrationRule(ElementType::Pyramid14, Integration::Full).size() == 27);
    CHECK(fem::core::integrationRule(ElementType::Pyramid14, Integration::Reduced).size() == 27);
    const fem::core::RecoveryRule& recovery = fem::core::recoveryRule(ElementType::Pyramid14);
    REQUIRE(recovery.points.size() == 5);
    REQUIRE(recovery.toNodes.rows() == static_cast<Eigen::Index>(kNodes));
    REQUIRE(recovery.toNodes.cols() == 5);
    // A linear field at the points comes back exactly at every node.
    const auto nodes = fem::core::referenceNodeCoordinates(ElementType::Pyramid14);
    const auto field = [](const Point& p) { return 1.0 + 2.0 * p[0] - 3.0 * p[1] + 0.5 * p[2]; };
    Eigen::VectorXd atPoints(5);
    for (Eigen::Index q = 0; q < 5; ++q) {
        atPoints(q) = field(recovery.points[static_cast<std::size_t>(q)].xi);
    }
    const Eigen::VectorXd atNodes = recovery.toNodes * atPoints;
    for (std::size_t i = 0; i < kNodes; ++i) {
        CHECK(std::abs(atNodes(static_cast<Eigen::Index>(i)) - field(nodes[i])) < 1e-12);
    }

    CHECK(qc::isQuadraticSolid(ElementType::Pyramid14));
    CHECK(qc::isElasticitySolid(ElementType::Pyramid14));
    CHECK(fem::core::hasQuadraticFaces(ElementType::Pyramid14));
    const auto faces = qc::quadraticFaces(ElementType::Pyramid14);
    REQUIRE(faces.size() == 5);
    int quads = 0;
    for (const qc::QuadraticFace& face : faces) {
        if (face.type == ElementType::Quad9) {
            ++quads;
            REQUIRE(face.count == 9);
            CHECK(face.nodes[8] == 13);
        } else {
            CHECK(face.type == ElementType::Tri6);
            CHECK(face.count == 6);
        }
    }
    CHECK(quads == 1);
}

TEST_CASE("REQ-029-12: one Pyramid14: rigid modes, constant strain, body force",
          "[core][quadratic]")
{
    // Only the six rigid modes, with the mid nodes moved.
    const ElementNodes curved = element(0.05);
    const Computed c = compute(curved, solidData());
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(c.k, Eigen::EigenvaluesOnly);
    const Eigen::VectorXd& values = solver.eigenvalues();
    int rank = 0;
    for (Eigen::Index i = 0; i < values.size(); ++i) {
        rank += values(i) > 1e-9 * values.cwiseAbs().maxCoeff() ? 1 : 0;
    }
    CHECK(rank == static_cast<int>(3 * kNodes) - 6);

    // A linear displacement: the stresses and strains at every node and the
    // centroid are the constant ones (distorted and curved element).
    Eigen::Matrix3d a;
    a << 1e-3, 2e-4, -3e-4, 5e-4, -2e-3, 1e-4, -4e-4, 3e-4, 1.5e-3;
    Eigen::Matrix<double, 6, 1> strain;
    strain << a(0, 0), a(1, 1), a(2, 2), a(0, 1) + a(1, 0), a(1, 2) + a(2, 1), a(2, 0) + a(0, 2);
    const Eigen::Matrix<double, 6, 1> stress = fem::core::elasticity3d(kE, kNu) * strain;
    const auto vec = [](const SolidTensor& t) {
        Eigen::Matrix<double, 6, 1> v;
        v << t.xx, t.yy, t.zz, t.xy, t.yz, t.zx;
        return v;
    };
    for (const double curve : {0.0, 0.05}) {
        CAPTURE(curve);
        const ElementNodes nodes = element(curve);
        std::vector<Eigen::Vector3d> u;
        u.reserve(static_cast<std::size_t>(nodes.count));
        for (int i = 0; i < nodes.count; ++i) {
            u.emplace_back(a * nodes.x[static_cast<std::size_t>(i)] +
                           Eigen::Vector3d(1e-3, 0.0, -2e-3));
        }
        const auto result = qc::quadraticSolidStresses(nodes, solidData(), u);
        REQUIRE(result);
        REQUIRE(result->count == static_cast<int>(kNodes));
        const double scale = stress.cwiseAbs().maxCoeff();
        for (std::size_t i = 0; i < kNodes; ++i) {
            CHECK((vec(result->stress.at(i)) - stress).cwiseAbs().maxCoeff() < 1e-10 * scale);
            CHECK((vec(result->strain.at(i)) - strain).cwiseAbs().maxCoeff() < 1e-12);
        }
        CHECK((vec(result->centroidStress) - stress).cwiseAbs().maxCoeff() < 1e-10 * scale);
    }

    // Body force: rho g V, V = 4/3 det(map) on the affine element.
    SolidData data = solidData();
    data.bodyForce = {1.0, -2.0, -9.81};
    const Computed loaded = compute(element(), data);
    Eigen::Vector3d total = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < kNodes; ++i) {
        total += loaded.f.segment<3>(static_cast<Eigen::Index>(3 * i));
    }
    const double volume = 4.0 / 3.0 * affineMap().determinant();
    CHECK((total - volume * data.bodyForce).norm() < 1e-12 * volume * 10.0);
}

TEST_CASE("REQ-029-12: pressure on the Pyramid14 base gives the Quad9 nodal forces",
          "[core][quadratic]")
{
    const ElementNodes nodes = element();
    const auto faces = qc::quadraticFaces(ElementType::Pyramid14);
    std::size_t base = faces.size();
    for (std::size_t f = 0; f < faces.size(); ++f) {
        if (faces[f].type == ElementType::Quad9) {
            base = f;
        }
    }
    REQUIRE(base < faces.size());
    const qc::QuadraticFace& face = faces[base];
    const double pressure = 2.5;
    SolidData data = solidData();
    data.hasFaces = true;
    data.faces.at(base).pressure = pressure;
    const Computed c = compute(nodes, data);

    // The base is a parallelogram: the Quad9 shares 1/36 (corners), 1/9
    // (mid nodes) and 4/9 (centre) of -p A n, with A n outward.
    const auto v = [&](int i) { return nodes.x[face.nodes[static_cast<std::size_t>(i)]]; };
    const Eigen::Vector3d areaVector = 0.5 * (v(2) - v(0)).cross(v(3) - v(1));
    CHECK(areaVector.dot(v(0) - nodes.x[4]) > 0.0);
    const Eigen::Vector3d load = -pressure * areaVector;
    std::array<bool, kNodes> onFace{};
    Eigen::Vector3d resultant = Eigen::Vector3d::Zero();
    for (int i = 0; i < face.count; ++i) {
        const double share = i < 4 ? 1.0 / 36.0 : (i < 8 ? 1.0 / 9.0 : 4.0 / 9.0);
        const auto n = face.nodes[static_cast<std::size_t>(i)];
        onFace.at(n) = true;
        CHECK((Eigen::Vector3d(c.f.segment<3>(Eigen::Index{3} * n)) - share * load).norm() <
              1e-12 * load.norm());
    }
    for (std::size_t n = 0; n < kNodes; ++n) {
        resultant += c.f.segment<3>(static_cast<Eigen::Index>(3 * n));
        if (!onFace.at(n)) {
            CHECK(c.f.segment<3>(static_cast<Eigen::Index>(3 * n)).norm() < 1e-12 * load.norm());
        }
    }
    CHECK((resultant - load).norm() < 1e-12 * load.norm());

    // Curved: on every face the resultant is -p times the vector area, from
    // the boundary curve of the face (1/2 closed integral of x cross dx).
    const ElementNodes curved = element(0.08);
    for (std::size_t fi = 0; fi < faces.size(); ++fi) {
        CAPTURE(fi);
        const qc::QuadraticFace& lf = faces[fi];
        SolidData d = solidData();
        d.hasFaces = true;
        d.faces.at(fi).pressure = 1.5;
        const Computed cf = compute(curved, d);
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        for (std::size_t n = 0; n < kNodes; ++n) {
            sum += cf.f.segment<3>(static_cast<Eigen::Index>(3 * n));
        }
        const int corners = lf.type == ElementType::Tri6 ? 3 : 4;
        Eigen::Vector3d area = Eigen::Vector3d::Zero();
        ShapeValues sv;
        for (int e = 0; e < corners; ++e) {
            const std::array<Eigen::Vector3d, 3> p = {
                curved.x[lf.nodes[static_cast<std::size_t>(e)]],
                curved.x[lf.nodes[static_cast<std::size_t>((e + 1) % corners)]],
                curved
                    .x[lf.nodes[static_cast<std::size_t>(corners) + static_cast<std::size_t>(e)]]};
            for (const auto& qp : fem::core::quadrature(ElementFamily::Line, 5)) {
                fem::core::evaluateShape(ElementType::Line3, qp.xi, sv);
                Eigen::Vector3d xq = Eigen::Vector3d::Zero();
                Eigen::Vector3d dx = Eigen::Vector3d::Zero();
                for (std::size_t i = 0; i < 3; ++i) {
                    xq += sv.n.at(i) * p.at(i);
                    dx += sv.dn.at(i)[0] * p.at(i);
                }
                area += 0.5 * qp.weight * xq.cross(dx);
            }
        }
        CHECK((sum + 1.5 * area).norm() < 1e-12 * area.norm());
    }
}
