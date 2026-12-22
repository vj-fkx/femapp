#include <fem/core/element_type.hpp>
#include <fem/core/shape_functions.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <random>
#include <vector>

using fem::core::ElementType;
using fem::core::ShapeValues;

namespace {

using Point = std::array<double, 3>;
using Field = std::function<double(const Point&)>;

constexpr int kPoints = 100;

// A random point of Gmsh's reference pyramid, up to `top` in z.
Point randomPoint(std::mt19937& random, double bottom = 0.0, double top = 1.0)
{
    std::uniform_real_distribution<double> height(bottom, top);
    std::uniform_real_distribution<double> symmetric(-1.0, 1.0);
    const double z = height(random);
    const double r = 1.0 - z;
    return {r * symmetric(random), r * symmetric(random), z};
}

ShapeValues pyramid13(const Point& xi)
{
    ShapeValues values;
    fem::core::evaluateShape(ElementType::Pyramid13, xi, values);
    return values;
}

// sum_i N_i(xi) f(x_i) for the 13 nodes.
double interpolate(const ShapeValues& values, const Field& f)
{
    const auto nodes = fem::core::referenceNodeCoordinates(ElementType::Pyramid13);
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

const std::vector<Field> kLinear = {
    [](const Point&) { return 1.0; },
    [](const Point& p) { return p[0]; },
    [](const Point& p) { return p[1]; },
    [](const Point& p) { return p[2]; },
};

const std::vector<Field> kQuadratic = {
    [](const Point& p) { return p[0] * p[0]; }, [](const Point& p) { return p[1] * p[1]; },
    [](const Point& p) { return p[2] * p[2]; }, [](const Point& p) { return p[0] * p[1]; },
    [](const Point& p) { return p[1] * p[2]; }, [](const Point& p) { return p[0] * p[2]; },
};

// The pyramid's nodes on each triangular face, in Tri6 order (corners a, b,
// apex; then the edges a-b, b-apex, apex-a), and on the base in Quad8 order.
constexpr std::array<std::array<std::size_t, 6>, 4> kTriangles = {{
    {0, 1, 4, 5, 9, 7},
    {1, 2, 4, 8, 11, 9},
    {2, 3, 4, 10, 12, 11},
    {3, 0, 4, 6, 7, 12},
}};
constexpr std::array<std::size_t, 8> kBase = {0, 1, 2, 3, 5, 8, 10, 6};

} // namespace

// REQ-028-02: Kronecker delta at the 13 nodes (the apex included),
// partition of unity and derivatives that add up to zero, also near and at
// the apex, with finite values there.
TEST_CASE("REQ-028-02: Pyramid13 is a Lagrange basis, finite at the apex", "[core][shape]")
{
    REQUIRE(fem::core::hasShapeFunctions(ElementType::Pyramid13));
    const auto nodes = fem::core::referenceNodeCoordinates(ElementType::Pyramid13);
    REQUIRE(nodes.size() == 13);
    for (std::size_t j = 0; j < nodes.size(); ++j) {
        const ShapeValues values = pyramid13(nodes[j]);
        REQUIRE(values.count == 13);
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
        const ShapeValues values = pyramid13(xi);
        REQUIRE(finite(values));
        double sum = 0.0;
        Point gradient{};
        for (std::size_t i = 0; i < 13; ++i) {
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
}

// REQ-028-02: linear completeness in the volume (with the derivatives: the
// Jacobian of the reference pyramid is the identity, at the apex too), and
// quadratic completeness on the base face; the Bedrosian functions are in
// fact complete to degree 2 in the volume as well.
TEST_CASE("REQ-028-02: Pyramid13 reproduces linear and quadratic fields", "[core][shape]")
{
    const auto nodes = fem::core::referenceNodeCoordinates(ElementType::Pyramid13);
    std::mt19937 random(9);
    std::vector<Point> points;
    points.reserve(static_cast<std::size_t>(kPoints) + 1);
    for (int p = 0; p < kPoints; ++p) {
        points.push_back(randomPoint(random));
    }
    points.push_back({0.0, 0.0, 1.0});
    for (const Point& xi : points) {
        INFO("at " << xi[0] << ", " << xi[1] << ", " << xi[2]);
        const ShapeValues values = pyramid13(xi);
        for (const Field& f : kLinear) {
            CHECK(std::abs(interpolate(values, f) - f(xi)) < 1e-13);
        }
        for (const Field& f : kQuadratic) {
            CHECK(std::abs(interpolate(values, f) - f(xi)) < 1e-13);
        }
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

    // On the base: the Quad8 space (x^2 y and x y^2 included).
    std::uniform_real_distribution<double> symmetric(-1.0, 1.0);
    const std::vector<Field> base = {
        [](const Point& p) { return p[0] * p[0]; },
        [](const Point& p) { return p[1] * p[1]; },
        [](const Point& p) { return p[0] * p[1]; },
        [](const Point& p) { return p[0] * p[0] * p[1]; },
        [](const Point& p) { return p[0] * p[1] * p[1]; },
    };
    for (int p = 0; p < kPoints; ++p) {
        const Point xi = {symmetric(random), symmetric(random), 0.0};
        const ShapeValues values = pyramid13(xi);
        for (const Field& f : base) {
            CHECK(std::abs(interpolate(values, f) - f(xi)) < 1e-13);
        }
    }
}

// REQ-028-02: on each triangular face the functions are the Tri6 functions
// of the face's nodes (so the pyramid matches a Tet10 there) and on the base
// the Quad8 functions (it matches a Hex20); the other nodes' functions
// vanish on the face.
TEST_CASE("REQ-028-02: Pyramid13 faces match Tri6 and Quad8", "[core][shape]")
{
    const auto nodes = fem::core::referenceNodeCoordinates(ElementType::Pyramid13);
    std::mt19937 random(13);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    std::uniform_real_distribution<double> symmetric(-1.0, 1.0);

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
            ShapeValues tri;
            fem::core::evaluateShape(ElementType::Tri6, {s, t, 0.0}, tri);
            const ShapeValues values = pyramid13(x);
            std::array<double, 13> expected{};
            for (std::size_t k = 0; k < 6; ++k) {
                expected.at(face.at(k)) = tri.n.at(k);
            }
            for (std::size_t i = 0; i < 13; ++i) {
                INFO("face " << f << ", function " << i);
                CHECK(std::abs(values.n.at(i) - expected.at(i)) < 1e-13);
            }
        }
    }

    for (int p = 0; p < kPoints; ++p) {
        const Point xi = {symmetric(random), symmetric(random), 0.0};
        ShapeValues quad;
        fem::core::evaluateShape(ElementType::Quad8, xi, quad);
        const ShapeValues values = pyramid13(xi);
        std::array<double, 13> expected{};
        for (std::size_t k = 0; k < 8; ++k) {
            expected.at(kBase.at(k)) = quad.n.at(k);
        }
        for (std::size_t i = 0; i < 13; ++i) {
            INFO("base, function " << i);
            CHECK(std::abs(values.n.at(i) - expected.at(i)) < 1e-13);
        }
    }
}

// REQ-028-02: the analytic derivatives agree with centred finite
// differences, also close to the apex.
TEST_CASE("REQ-028-02: Pyramid13 derivatives match finite differences", "[core][shape]")
{
    constexpr double kStep = 1e-7;
    std::mt19937 random(17);
    for (int p = 0; p < kPoints; ++p) {
        // Inside, away from the faces by more than the step.
        const Point xi =
            p % 2 == 0 ? randomPoint(random, 0.0, 0.9) : randomPoint(random, 0.9, 0.99);
        const Point shrunk = {0.98 * xi[0], 0.98 * xi[1], xi[2] + 1e-5};
        const ShapeValues at = pyramid13(shrunk);
        for (std::size_t k = 0; k < 3; ++k) {
            Point forward = shrunk;
            Point backward = shrunk;
            forward.at(k) += kStep;
            backward.at(k) -= kStep;
            const ShapeValues plus = pyramid13(forward);
            const ShapeValues minus = pyramid13(backward);
            for (std::size_t i = 0; i < 13; ++i) {
                const double fd = (plus.n.at(i) - minus.n.at(i)) / (2.0 * kStep);
                INFO("function " << i << ", direction " << k << ", z " << shrunk[2]);
                CHECK(std::abs(fd - at.dn.at(i).at(k)) < 1e-6 * (1.0 + std::abs(fd)));
            }
        }
    }
}
